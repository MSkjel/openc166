/* memcpy for _far and _huge pointers with near data (the tiny and small
 * models, where memcpy takes near pointers): the compiler calls it for a
 * copy that involves one, near pointers converted. _huge pointers, so a
 * copy may cross a page or segment boundary, and a 32-bit size, as a loop
 * with a long counter turns into. */
void _huge *__hmemcpy(void _huge *dst, const void _huge *src, unsigned long n) {
  unsigned char _huge *d = dst;
  const unsigned char _huge *s = src;
  while (n--)
    *d++ = *s++;
  return dst;
}
