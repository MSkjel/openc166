// SPDX-License-Identifier: MIT
// The assembler driver: runs passes over a source text until every label
// address is stable, then emits machine code, a listing and diagnostics.
#pragma once

#include "diag.hpp"
#include "isa/isa_types.hpp"
#include "value.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace oc166 {

// Reads a file, or returns std::nullopt if it cannot be read.
using FileReader = std::function<std::optional<std::string>(const std::string& path)>;

// The assembler whose language a source is written in.
enum class Dialect : std::uint8_t {
    Keil,     // Keil A166
    Tasking,  // TASKING a166, with the part of its m166 preprocessor that openc166 supports
};

// A source text and the name of its file, for diagnostics and $INCLUDE.
struct Source {
    std::string file_name;
    std::string text;
};

struct AssembleOptions {
    // The language of the source. See docs/compatibility.md for what the
    // TASKING dialect covers.
    Dialect dialect = Dialect::Keil;
    // Controls read before the first line of each source, as if given on
    // the assembler's command line: "MOD167", "CASE", "SET(DEBUG=1)" or, for
    // TASKING sources, "STDNAMES(reg.def)" and m166's "DEFINE(name,text)".
    // They are written without the '$'.
    std::vector<std::string> controls;
    // Name of the source file, used in diagnostics. $INCLUDE also searches
    // the directory of this file.
    std::string file_name = "<input>";
    // CPU selected before the source is read; $MOD167 in the source also
    // selects the C167. TASKING sources always use the C167 (EXTEND).
    isa::Cpu cpu = isa::Cpu::C166;
    // Address of code outside any section, and the lowest address used for
    // sections without AT (see section_addresses).
    std::int64_t origin = 0;
    // Addresses for sections without AT, by section name, like L166's
    // SECTIONS control. openc166 puts the other sections without AT in the
    // order in which they first appear, each at the lowest free address from
    // the origin on that suits its alignment and type, as L166 does. Names
    // ignore case; if one appears more than once, the last address counts.
    std::vector<std::pair<std::string, std::int64_t>> section_addresses;
    // An address range [first, last] (both inclusive).
    struct Range {
        std::int64_t first = 0;
        std::int64_t last = 0;
    };
    // Address ranges for the sections of a class, like L166's CLASSES
    // control: a section without AT and without an address of its own whose
    // class (ignoring case) is listed goes in the first of its ranges where it
    // fits, instead of anywhere from the origin on. Ranges of the same class
    // given more than once add up, in order.
    std::vector<std::pair<std::string, Range>> class_ranges;
    // Addresses no section without AT may use, like L166's RESERVE control.
    std::vector<Range> reserved;
    // The data pages DPP0..DPP3 hold when the program runs, like the SND
    // and LINEAR controls of TASKING's locator: NOF x is x's 16-bit address
    // through the DPP that holds its page. With dpps_given, a DATA section
    // without AT goes only in pages that a DPP holds.
    std::array<std::int64_t, 4> dpps{0, 1, 2, 3};
    bool dpps_given = false;
    // Library modules, like the members of an L166 library: each is linked
    // only if it makes PUBLIC or GLOBAL a name that a linked module declares
    // EXTERN and no linked module defines yet; it may then pull in others in
    // turn. When several define a name, the first one listed is used. Linked
    // library modules follow the other modules, in this order.
    std::vector<Source> libraries;
    // Directories searched by $INCLUDE. The order is: the current directory,
    // the directory of file_name, these directories, then the directories
    // given by $INCDIR in the source. A bare file name that is found nowhere
    // falls back to the copy built into openc166 (inc/REG167.INC).
    std::vector<std::string> include_dirs;
    // Warning codes reported as errors ("A111"; "ALL" for every warning),
    // so that a build fails on them. Case is ignored.
    std::vector<std::string> warnings_as_errors;
    // Reads include files. The default reads from the file system and, like
    // Windows, ignores the case of file names.
    FileReader read_file;
};

// Bytes emitted at consecutive addresses.
struct Chunk {
    std::int64_t address = 0;
    std::vector<std::uint8_t> bytes;
};

struct ListingLine {
    int module = 0;     // index into AssemblyResult::modules
    int line = 0;       // counts the lines of all files of the module, as Keil's listing does
    std::string file;   // file the line comes from
    int file_line = 0;  // line number within 'file'
    int level = 0;      // $INCLUDE nesting depth; 0 for the main source
    int macro_level = 0;  // nesting depth of macro, REPT, IRP and IRPC expansions; 0 outside them
    // For a line of an expansion (macro_level > 0): the file and line where
    // its body line was written. 'file' and 'file_line' give the call site.
    std::string macro_file;
    int macro_line = 0;
    // Set after a line marker (# 42 "main.c"): the line of the program the
    // assembly was made from, such as C, that the line belongs to.
    std::string source_file;
    int source_line = 0;
    bool skipped = false;  // in a false IF block: not assembled, listed without a line number
    // Left out of the printed listing: by $NOLIST, by $NOCOND (assembly is
    // off after it), or a line of a macro expansion under $NOGEN (the
    // default). A hidden line with a diagnostic is still printed.
    bool hidden = false;
    bool eject = false;  // $EJECT: the listing starts a new page after this line
    bool has_address = false;
    // In a BIT section, the address counts bits: byte address * 8 + bit.
    bool bit_address = false;
    std::int64_t address = 0;
    std::vector<std::uint8_t> bytes;
    std::optional<Value> value;  // value assigned by EQU, SET or BIT
    std::string source;
    std::vector<std::size_t> diagnostics;  // indices into AssemblyResult::diagnostics
};

// Extern: declared with EXTERN; its value comes from the PUBLIC or GLOBAL
// symbol of that name in another module.
enum class SymbolKind : std::uint8_t { Label, Equ, Set, Bit, Lit, Extern };

struct Symbol {
    std::string name;
    SymbolKind kind = SymbolKind::Label;
    Value value;  // unused for a LIT
    int line = 0;  // listing line (ListingLine::line) of the definition
    std::string text;  // replacement text of a LIT; type of an EXTERN (WORD, DATA4, ...)
    int module = 0;  // index into AssemblyResult::modules
    bool exported = false;  // named by PUBLIC or GLOBAL, so other modules can use it
    bool listed = true;  // false if defined under $NOSYMLIST: left out of the printed symbol table
    // $XREF: the listing lines that use the symbol, in order. Empty without $XREF.
    std::vector<int> refs;
};

// What a module's listing controls ask of the printed listing.
struct ListingOptions {
    bool symbols = true;  // $NOSYMBOLS: no symbol table
    bool xref = false;    // $XREF: the symbol table shows where each symbol is defined and used
    // Lines on a page, the page header included; 0 for no page breaks other
    // than $EJECT (the default, unlike Keil; $PAGING or $PAGELENGTH turn
    // them on).
    int page_length = 0;
    int page_width = 0;  // $PAGEWIDTH: longer lines are wrapped; 0 for no limit
    std::string title;   // the last $TITLE, shown in the page headers
};

// Where a section went.
struct SectionInfo {
    enum class Placement : std::uint8_t {
        At,       // AT in the source
        Given,    // AssembleOptions::section_addresses
        Located,  // chosen by openc166
    };
    std::string name;
    std::string type;   // CODE, DATA, CONST, HDATA, HCONST, XDATA, XCONST or BIT
    std::string align;  // BIT, BYTE, WORD, DWORD, PAGE, SEGMENT, BITADDRESSABLE or PECADDRESSABLE
    std::int64_t address = 0;
    std::int64_t size = 0;  // in bytes; a BIT section counts every byte it touches
    Placement placement = Placement::Located;
    std::string class_name;  // as in the SECTION line, or empty
    std::string group;       // name of its DGROUP or CGROUP as first spelled, or empty
    int bit = 0;             // BIT section: the bit (0..7) of 'address' it starts at
    std::int64_t bit_size = 0;  // size in bits (8 * size for other sections)
};

struct AssemblyResult {
    std::vector<Diagnostic> diagnostics;
    std::vector<Chunk> chunks;  // in source order
    std::vector<ListingLine> listing;
    std::vector<Symbol> symbols;  // sorted by name, then module
    // In order of first appearance. Parts of a section in several modules
    // that L166 would combine count as one section.
    std::vector<SectionInfo> sections;
    std::vector<std::string> modules;  // file name of each source
    // How many of the last 'modules' are library modules that were linked
    // (AssembleOptions::libraries).
    std::size_t library_modules = 0;
    std::vector<ListingOptions> listing_options;  // of each module
    isa::Cpu cpu = isa::Cpu::C166;
    int passes = 0;

    std::size_t error_count() const;
    std::size_t warning_count() const;
    bool ok() const { return error_count() == 0; }
};

// Assembles a complete source text.
AssemblyResult assemble(std::string_view source, const AssembleOptions& options = {});

// Assembles several modules and links them into one program, as A166 and
// L166 would: EXTERN symbols take the value of the PUBLIC or GLOBAL symbol
// of that name in another module, and parts of a section with the same name
// and class that are PUBLIC, GLOBAL or COMMON in each module are combined.
// options.file_name is not used; code outside sections in each module
// starts at options.origin.
AssemblyResult assemble(const std::vector<Source>& sources, const AssembleOptions& options = {});

// The emitted bytes as runs of consecutive addresses, sorted by address.
// Chunks that touch or overlap are joined; where they overlap the later
// one wins, as in flat_image().
std::vector<Chunk> memory_runs(const AssemblyResult& result);

// One contiguous memory image.
struct FlatImage {
    std::int64_t base = 0;
    std::vector<std::uint8_t> bytes;
};

// Lays the emitted chunks out as a single image starting at 'base' (default:
// the lowest emitted address). Gaps are filled with 'fill'. Throws
// std::invalid_argument if a chunk lies below 'base' or the image would
// exceed 16 MB.
FlatImage flat_image(const AssemblyResult& result, std::optional<std::int64_t> base = std::nullopt,
                     std::uint8_t fill = 0xFF);

// The emitted chunks as Intel HEX text: data records (type 00) of up to
// 'record_size' bytes (1..255), an extended linear address record (type 04)
// before the first record of each 64 KB bank, and an end-of-file record
// (type 01). Lines end with CR LF, as OH166 writes them. Only the bytes used
// are written: gaps stay empty. Where chunks overlap, the later one wins, as
// in flat_image(). Throws std::invalid_argument for a bad record size.
std::string format_intel_hex(const AssemblyResult& result, int record_size = 16);

// The emitted chunks as Motorola S-records: a header (S0), data records of
// up to 'record_size' bytes, a record count (S5) and an end record.
// 'address_size' selects the data records: 2 for S1/S9, 3 for S2/S8, 4 for
// S3/S7, or 0 for the smallest that holds every address. Lines end with CR
// LF. Throws std::invalid_argument if an address does not fit or the record
// size is out of range (1..252 for S1, 1..251 for S2, 1..250 for S3).
std::string format_srec(const AssemblyResult& result, int record_size = 16, int address_size = 0);

// The program as an ELF executable for the C166 (EM_C166) with DWARF 4
// debug information: one loadable segment per run of bytes, sections named
// after the assembler's sections, the labels in .symtab and as DWARF
// labels, and a line table (code from macros maps to the line of the macro
// body). Throws std::invalid_argument if an address does not fit.
std::vector<std::uint8_t> format_elf(const AssemblyResult& result);

// "file:line:column: error A62: message"
std::string format_diagnostic(const Diagnostic& d);

// Human-readable listing with addresses, code bytes and diagnostics.
std::string format_listing(const AssemblyResult& result);

// Debug information as JSON, for the simulator and debugger
// (docs/debug-info.md describes the format): the files, sections and
// symbols, and for every line that emitted bytes its address, size, file
// and line, the chain of $INCLUDE lines that led to it and, for a line of a
// macro, REPT, IRP or IRPC expansion, the line of the body it came from.
std::string format_debug_info(const AssemblyResult& result);

}  // namespace oc166
