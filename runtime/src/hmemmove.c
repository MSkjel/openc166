/* memmove for _far and _huge pointers with near data (the tiny and small
 * models, where memmove takes near pointers): the compiler calls it for a
 * move that involves one, near pointers converted. _huge pointers compare
 * as whole addresses, so the direction is right across segments. */
void _huge *__hmemmove(void _huge *dst, const void _huge *src, unsigned long n) {
  unsigned char _huge *d = dst;
  const unsigned char _huge *s = src;
  if (d < s) {
    while (n--)
      *d++ = *s++;
  } else {
    d += n;
    s += n;
    while (n--)
      *--d = *--s;
  }
  return dst;
}
