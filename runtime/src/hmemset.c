/* memset for _far and _huge pointers with near data (the tiny and small
 * models, where memset takes a near pointer): the compiler calls it for a
 * fill through one. _huge pointer, 32-bit size, as __hmemcpy. */
void _huge *__hmemset(void _huge *dst, int c, unsigned long n) {
  unsigned char _huge *d = dst;
  while (n--)
    *d++ = (unsigned char)c;
  return dst;
}
