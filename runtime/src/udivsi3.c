/* 32-bit unsigned division and remainder.
 *
 * A divisor below 10000H (but not 0) goes to the C167's divider: DIVU
 * divides the high word, leaving its quotient in MDL and its remainder in
 * MDH; DIVLU then divides MDH:MDL = remainder:low word, whose quotient
 * fits in 16 bits because the remainder is below the divisor. About 20
 * instructions instead of the loop's 32 rounds. Interrupt functions save
 * MDC, MDH and MDL when they call a function or divide, so an interrupt
 * between the two instructions does not disturb them.
 *
 * Every other divisor, and 0 (which the hardware does not define), takes
 * the shift and subtract loop, so division by zero still gives a quotient
 * of 0FFFFFFFFH and the dividend as the remainder. Only shifts by
 * constants: a variable 32-bit shift would call __ashlsi3 and friends. */

__attribute__((noinline)) static unsigned long divmod(unsigned long n,
                                                    unsigned long d,
                                                    unsigned long *rem) {
  if (d != 0 && (d >> 16) == 0) {
    unsigned qh, ql, r;
    __asm__("MOV MDL, %3\n\tDIVU %5\n\t"
            "MOV %0, MDL\n\tMOV MDL, %4\n\tDIVLU %5\n\t"
            "MOV %1, MDL\n\tMOV %2, MDH"
            : "=&r"(qh), "=&r"(ql), "=r"(r)
            : "r"((unsigned)(n >> 16)), "r"((unsigned)n), "r"((unsigned)d));
    *rem = r;
    return ((unsigned long)qh << 16) | ql;
  }
  unsigned long q = 0, r = 0;
  for (int i = 0; i < 32; i++) {
    r = (r << 1) | (n >> 31);
    n <<= 1;
    q <<= 1;
    if (r >= d) {
      r -= d;
      q |= 1;
    }
  }
  *rem = r;
  return q;
}

unsigned long __udivsi3(unsigned long n, unsigned long d) {
  unsigned long r;
  return divmod(n, d, &r);
}

unsigned long __umodsi3(unsigned long n, unsigned long d) {
  unsigned long r;
  divmod(n, d, &r);
  return r;
}

long __divsi3(long n, long d) {
  int neg = (n < 0) != (d < 0);
  unsigned long r;
  unsigned long q = divmod(n < 0 ? -(unsigned long)n : (unsigned long)n,
                           d < 0 ? -(unsigned long)d : (unsigned long)d, &r);
  return neg ? -(long)q : (long)q;
}

long __modsi3(long n, long d) {
  unsigned long r;
  divmod(n < 0 ? -(unsigned long)n : (unsigned long)n,
         d < 0 ? -(unsigned long)d : (unsigned long)d, &r);
  return n < 0 ? -(long)r : (long)r;
}
