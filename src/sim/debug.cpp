// SPDX-License-Identifier: MIT
#include "sim/debug.hpp"

#include <algorithm>

namespace oc166::sim {

bool is_call(const dis::Insn& insn) {
    const auto m = insn.mnemonic();
    return m == "CALLA" || m == "CALLI" || m == "CALLR" || m == "CALLS" || m == "PCALL" || m == "TRAP";
}

bool is_return(const dis::Insn& insn) {
    const auto m = insn.mnemonic();
    return m == "RET" || m == "RETS" || m == "RETP" || m == "RETI";
}

Debugger::Debugger(Machine& m) : m_(m) {
    install();
    checkpoint();
}

Debugger::~Debugger() {
    m_.on_access = nullptr;
    m_.on_fetch = nullptr;
    m_.fetch_filter = nullptr;
    m_.fetch_page_filter = nullptr;
    m_.filter_access = false;
}

void Debugger::install() {
    // Only fetches at a possible breakpoint address reach the hook (or the
    // first one after a resume, which may skip its breakpoint).
    m_.fetch_filter = bp_filter_.data();
    m_.fetch_page_filter = bp_pages_.data();
    m_.on_fetch = [this](Addr pc) {
        if (replaying_ || by_address_.empty()) return false;
        if (m_.fetch_skip) {
            m_.fetch_skip = false;
            return false;
        }
        auto [lo, hi] = by_address_.equal_range(pc);
        for (auto it = lo; it != hi; ++it) {
            Breakpoint& bp = breakpoints_.at(it->second);
            if (!bp.enabled) continue;
            if (bp.condition && !bp.condition(m_)) continue;
            ++bp.hits;
            hit_.reason = Stop::Breakpoint;
            hit_.id = bp.id;
            return true;
        }
        return false;
    };
    // Only accesses near a watchpoint reach the hook (update_watch_filter).
    m_.filter_access = true;
    m_.clear_watch_access();
    m_.on_access = [this](const Access& a) {
        if (watchpoints_.empty()) return;
        for (auto& [id, w] : watchpoints_) {
            if (!w.enabled) continue;
            if (a.address + a.size <= w.start || a.address >= w.end) continue;
            bool match = false;
            if ((w.kinds & static_cast<unsigned>(WatchKind::Read)) && a.kind == AccessKind::Read) match = true;
            if ((w.kinds & static_cast<unsigned>(WatchKind::Write)) && a.kind == AccessKind::Write) match = true;
            if ((w.kinds & static_cast<unsigned>(WatchKind::Change)) && a.kind == AccessKind::Write) {
                // Compare the bytes of the watched word that changed.
                std::uint16_t diff = static_cast<std::uint16_t>(a.value ^ a.old);
                std::uint16_t mask = w.mask;
                if (a.size == 1) mask = static_cast<std::uint16_t>((a.address & 1) ? (mask >> 8) : (mask & 0xFF));
                if (diff & mask) match = true;
            }
            if (!match) continue;
            if (w.condition && !w.condition(m_, a)) continue;
            if (!replaying_) ++w.hits;
            if (hit_.reason == Stop::None) {
                hit_.reason = Stop::Watchpoint;
                hit_.id = id;
                hit_.access = a;
            }
            m_.stop_after_instruction();
        }
    };
}

int Debugger::add_breakpoint(Addr address, std::function<bool(Machine&)> condition) {
    Breakpoint bp;
    bp.id = next_id_++;
    bp.address = address & 0xFFFFFF;
    bp.condition = std::move(condition);
    by_address_.emplace(bp.address, bp.id);
    bp_filter_[(bp.address >> 1) & 0xFFFF] = 1;
    bp_pages_[(bp.address >> 8) & 0x1FF] = 1;
    breakpoints_.emplace(bp.id, std::move(bp));
    return next_id_ - 1;
}

bool Debugger::remove_breakpoint(int id) {
    auto it = breakpoints_.find(id);
    if (it == breakpoints_.end()) return false;
    auto [lo, hi] = by_address_.equal_range(it->second.address);
    for (auto i = lo; i != hi; ++i)
        if (i->second == id) {
            by_address_.erase(i);
            break;
        }
    breakpoints_.erase(it);
    update_bp_filter();
    return true;
}

void Debugger::update_bp_filter() {
    std::fill(bp_filter_.begin(), bp_filter_.end(), 0);
    std::fill(bp_pages_.begin(), bp_pages_.end(), 0);
    for (const auto& [a, id] : by_address_) {
        bp_filter_[(a >> 1) & 0xFFFF] = 1;
        bp_pages_[(a >> 8) & 0x1FF] = 1;
    }
}

int Debugger::add_watchpoint(Addr start, Addr size, unsigned kinds, std::uint16_t mask,
                             std::function<bool(Machine&, const Access&)> condition) {
    Watchpoint w;
    w.id = next_id_++;
    w.start = start & 0xFFFFFF;
    w.end = w.start + std::max<Addr>(size, 1);
    w.kinds = kinds;
    w.mask = mask;
    w.condition = std::move(condition);
    watchpoints_.emplace(w.id, std::move(w));
    update_watch_filter();
    return next_id_ - 1;
}

bool Debugger::remove_watchpoint(int id) {
    if (!watchpoints_.erase(id)) return false;
    update_watch_filter();
    return true;
}

void Debugger::update_watch_filter() {
    m_.clear_watch_access();
    for (const auto& [id, w] : watchpoints_) m_.watch_access(w.start, std::min<Addr>(w.end, 0x1000000));
}

void Debugger::checkpoint() {
    const std::uint64_t n = m_.instructions();
    if (!checkpoints_.empty() && checkpoints_.rbegin()->first >= n) {
        // After going back in time, later checkpoints are still valid (the
        // run is deterministic) unless the state was changed by hand.
        if (checkpoints_.count(n)) return;
    }
    checkpoints_[n] = m_.save();
    checkpoint_base_ = n;
    next_checkpoint_ = n + interval_;
    if (checkpoints_.size() > limit_) {
        // Thin out: drop every second checkpoint of the older half, keeping
        // the first (the start of the history).
        std::size_t i = 0;
        const std::size_t half = checkpoints_.size() / 2;
        for (auto it = std::next(checkpoints_.begin()); it != checkpoints_.end() && i < half; ++i) {
            if (i % 2 == 0)
                it = checkpoints_.erase(it);
            else
                ++it;
        }
    }
}

void Debugger::clear_history() {
    checkpoints_.clear();
    checkpoint();
}

Stop Debugger::raw_step(bool stop_at_breakpoints, bool skip_current_breakpoint) {
    const bool was_replaying = replaying_;
    if (!stop_at_breakpoints) replaying_ = true;
    m_.fetch_skip = skip_current_breakpoint;
    const std::uint64_t before = m_.instructions();
    Stop s = Stop::None;
    // Interrupt and trap entries do not count as instructions: keep going
    // until one instruction has completed.
    for (int guard = 0; guard < 64 && m_.instructions() == before; ++guard) {
        s = m_.step();
        if (s != Stop::None) break;
    }
    m_.fetch_skip = false;
    replaying_ = was_replaying;
    at_bp_ = s == Stop::Breakpoint;
    const std::uint64_t n = m_.instructions();
    if (!replaying_ && n > before && (n >= next_checkpoint_ || n < checkpoint_base_)) checkpoint_due(n);
    return s;
}

void Debugger::checkpoint_due(std::uint64_t n) {
    // The newest checkpoint at or before now (after going back in time,
    // newer ones exist).
    auto it = checkpoints_.upper_bound(n);
    if (it == checkpoints_.begin() || n - std::prev(it)->first >= interval_) {
        checkpoint();
    } else {
        checkpoint_base_ = std::prev(it)->first;
        next_checkpoint_ = checkpoint_base_ + interval_;
    }
}

StopInfo Debugger::step() {
    hit_ = {};
    Stop s = raw_step(true, true);
    // EXT and ATOMIC sequences step as one unit.
    while (s == Stop::None && m_.ext().left > 0) s = raw_step(true, true);
    StopInfo r = hit_;
    r.reason = s;
    return r;
}

StopInfo Debugger::cont(std::uint64_t max_instructions) {
    hit_ = {};
    const std::uint64_t end = max_instructions ? m_.instructions() + max_instructions : ~std::uint64_t{0};
    bool first = true;
    while (m_.instructions() < end) {
        const Stop s = raw_step(true, first);
        first = false;
        if (s != Stop::None) {
            StopInfo r = hit_;
            r.reason = s;
            return r;
        }
    }
    return {};
}

StopInfo Debugger::run_until_cycle(std::uint64_t cycle) {
    hit_ = {};
    // Skip the breakpoint at the PC only when resuming from it: a run that ended
    // by its cycle limit right at a breakpoint has not checked it yet.
    bool first = at_bp_;
    while (m_.cycles() < cycle) {
        Stop s = Stop::None;
        if (first || replaying_) {
            s = raw_step(true, first);
        } else {
            // Plain instructions in one go, each as a raw_step(true, false) of its own.
            const std::uint64_t start = m_.instructions();
            s = m_.run_plain(std::min(cycle, timer_due_), start < checkpoint_base_ ? start : next_checkpoint_);
            const std::uint64_t ran = m_.instructions();
            if (ran > start) {
                at_bp_ = false;
                if (ran >= next_checkpoint_ || ran < checkpoint_base_) checkpoint_due(ran);
                if (m_.cycles() >= timer_due_) run_host_timers();
                if (s != Stop::None) {
                    StopInfo r = hit_;
                    r.reason = s;
                    return r;
                }
                continue;
            }
            // raw_step(true, false), inline.
            const std::uint64_t before = m_.instructions();
            for (int guard = 0; guard < 64 && m_.instructions() == before; ++guard) {
                s = m_.step();
                if (s != Stop::None) break;
            }
            at_bp_ = s == Stop::Breakpoint;
            const std::uint64_t n = m_.instructions();
            if (n > before && (n >= next_checkpoint_ || n < checkpoint_base_)) checkpoint_due(n);
        }
        first = false;
        if (m_.cycles() >= timer_due_) run_host_timers();
        if (s == Stop::Idle) {
            // Nothing will happen before the next input: let time pass.
            return {};
        }
        if (s != Stop::None) {
            StopInfo r = hit_;
            r.reason = s;
            return r;
        }
    }
    return {};
}

void Debugger::add_host_timer(std::uint64_t due, HostAction action) {
    timers_.push_back({due, timer_seq_++, std::move(action)});
    timer_due_ = std::min(timer_due_, due);
}

void Debugger::run_host_timers() {
    for (;;) {
        HostTimer* t = nullptr;
        for (auto& x : timers_)
            if (x.due <= m_.cycles() && (!t || x.due < t->due || (x.due == t->due && x.seq < t->seq))) t = &x;
        if (!t) break;
        const std::uint64_t next = t->action(m_, t->due);
        if (next) {
            t->due = next;
            t->seq = timer_seq_++;
        } else {
            timers_.erase(timers_.begin() + (t - timers_.data()));
        }
    }
    timer_due_ = ~std::uint64_t{0};
    for (const auto& x : timers_) timer_due_ = std::min(timer_due_, x.due);
}

StopInfo Debugger::step_over(std::uint64_t max_instructions) {
    auto insn = m_.decode_at(m_.pc());
    if (!insn || !is_call(*insn)) return step();
    const Addr ret = (m_.pc() & 0xFF0000) | ((m_.ip() + insn->size) & 0xFFFF);
    const std::uint16_t sp = m_.sfr_get(reg::SP);
    const int id = add_breakpoint(ret, [sp](Machine& mm) { return mm.sfr_get(reg::SP) >= sp; });
    breakpoints_.at(id).temporary = true;
    StopInfo r = cont(max_instructions);
    remove_breakpoint(id);
    if (r.reason == Stop::Breakpoint && r.id == id) r = {};
    return r;
}

StopInfo Debugger::step_range(const std::vector<std::pair<Addr, Addr>>& ranges, bool over_calls,
                              std::uint64_t max_instructions) {
    hit_ = {};
    auto inside = [&](Addr pc) {
        return std::any_of(ranges.begin(), ranges.end(), [pc](const auto& r) { return r.first <= pc && pc < r.second; });
    };
    const std::uint64_t end = max_instructions ? m_.instructions() + max_instructions : ~std::uint64_t{0};
    auto stopped = [&](Stop s) {
        StopInfo r = hit_;
        r.reason = s;
        return r;
    };
    bool first = true;
    while (m_.instructions() < end) {
        auto insn = m_.decode_at(m_.pc());
        if (over_calls && insn && is_call(*insn)) {
            // Run to the return address with the stack back where it is.
            const Addr ret = (m_.pc() & 0xFF0000) | ((m_.ip() + insn->size) & 0xFFFF);
            const std::uint16_t sp = m_.sfr_get(reg::SP);
            const int id = add_breakpoint(ret, [sp](Machine& mm) { return mm.sfr_get(reg::SP) >= sp; });
            breakpoints_.at(id).temporary = true;
            Stop s = Stop::None;
            for (bool f = first; s == Stop::None && m_.instructions() < end; f = false) s = raw_step(true, f);
            remove_breakpoint(id);
            if (s == Stop::Breakpoint && hit_.id == id) {
                hit_ = {};
                if (!inside(m_.pc())) return {};
                // The next step checks the user's breakpoints at the return
                // address.
                first = false;
                continue;
            }
            if (s != Stop::None) return stopped(s);
            return {};
        }
        Stop s = raw_step(true, first);
        // EXT and ATOMIC sequences step as one unit.
        while (s == Stop::None && m_.ext().left > 0) s = raw_step(true, true);
        first = false;
        if (s != Stop::None) return stopped(s);
        if (!inside(m_.pc())) return {};
    }
    return {};
}

StopInfo Debugger::step_out(std::uint64_t max_instructions) {
    hit_ = {};
    const std::uint16_t sp = m_.sfr_get(reg::SP);
    const std::uint64_t end = max_instructions ? m_.instructions() + max_instructions : ~std::uint64_t{0};
    bool first = true;
    while (m_.instructions() < end) {
        auto insn = m_.decode_at(m_.pc());
        const bool ret = insn && is_return(*insn);
        const Stop s = raw_step(true, first);
        first = false;
        if (s != Stop::None) {
            StopInfo r = hit_;
            r.reason = s;
            return r;
        }
        if (ret && m_.sfr_get(reg::SP) > sp) return {};
    }
    return {};
}

bool Debugger::goto_instruction(std::uint64_t target) {
    if (target < m_.instructions()) {
        auto it = checkpoints_.upper_bound(target);
        if (it == checkpoints_.begin()) return false;
        --it;
        m_.load(it->second);
    }
    replaying_ = true;
    while (m_.instructions() < target) {
        const std::uint64_t before = m_.instructions();
        const Stop s = raw_step(false, false);
        if (s != Stop::None && s != Stop::Watchpoint && m_.instructions() == before) break;
    }
    replaying_ = false;
    hit_ = {};
    return m_.instructions() == target;
}

StopInfo Debugger::reverse_step() {
    const std::uint64_t now = m_.instructions();
    StopInfo r;
    if (now == 0 || now <= history_start()) {
        r.history_start = true;
        return r;
    }
    // A step may cover several instructions (an EXT sequence): go back to
    // the start of the step that ended here.
    std::uint64_t target = now - 1;
    goto_instruction(target);
    // If 'target' is inside a sequence, back up to the sequence's start.
    while (m_.ext().left > 0 && target > history_start()) goto_instruction(--target);
    return r;
}

std::optional<std::uint64_t> Debugger::last_hit_between(std::uint64_t from, std::uint64_t to) {
    if (!goto_instruction(from)) return std::nullopt;
    std::optional<std::uint64_t> last;
    replaying_ = true;  // breakpoints do not stop; watchpoints still report
    while (m_.instructions() < to) {
        for (auto [lo, hi] = by_address_.equal_range(m_.pc()); lo != hi; ++lo) {
            const Breakpoint& bp = breakpoints_.at(lo->second);
            if (bp.enabled && !bp.temporary && (!bp.condition || bp.condition(m_))) last = m_.instructions();
        }
        hit_ = {};
        const std::uint64_t before = m_.instructions();
        raw_step(false, false);
        if (m_.instructions() == before) break;
        if (hit_.reason == Stop::Watchpoint && m_.instructions() < to) last = m_.instructions();
    }
    replaying_ = false;
    hit_ = {};
    return last;
}

StopInfo Debugger::reverse_continue() {
    const std::uint64_t now = m_.instructions();
    // Search the history segment by segment, newest first.
    std::vector<std::uint64_t> starts;
    for (const auto& [n, s] : checkpoints_)
        if (n < now) starts.push_back(n);
    std::uint64_t end = now;
    // Watchpoint hit counters must not count replays.
    std::map<int, std::uint64_t> wp_hits, bp_hits;
    for (auto& [id, w] : watchpoints_) wp_hits[id] = w.hits;
    for (auto& [id, b] : breakpoints_) bp_hits[id] = b.hits;
    std::optional<std::uint64_t> found;
    for (auto it = starts.rbegin(); it != starts.rend() && !found; ++it) {
        found = last_hit_between(*it, end);
        end = *it;
    }
    for (auto& [id, w] : watchpoints_) w.hits = wp_hits[id];
    for (auto& [id, b] : breakpoints_) b.hits = bp_hits[id];
    StopInfo r;
    if (!found) {
        goto_instruction(history_start());
        r.history_start = true;
        return r;
    }
    goto_instruction(*found);
    // A breakpoint here, or else the watchpoint of the instruction before:
    // re-run that instruction to report its access.
    for (auto [lo, hi] = by_address_.equal_range(m_.pc()); lo != hi; ++lo) {
        r.reason = Stop::Breakpoint;
        r.id = lo->second;
        return r;
    }
    if (*found > 0 && goto_instruction(*found - 1)) {
        hit_ = {};
        replaying_ = true;
        raw_step(false, false);
        replaying_ = false;
        r = hit_;
        r.reason = Stop::Watchpoint;
        hit_ = {};
    }
    return r;
}

}  // namespace oc166::sim
