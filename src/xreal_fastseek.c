#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdint.h>
#include <string.h>
#include <sys/select.h>
#include <unistd.h>
#include "xreal_stream_io.h"
// Only the get_pic wait on the tested XREAL codec build. Keep all other waits
// unchanged.
int select(int n, fd_set *r, fd_set *w, fd_set *e, struct timeval *tv) {
  int (*real)(int, fd_set *, fd_set *, fd_set *, struct timeval *) = dlsym(RTLD_NEXT, "select");
  void *pc = __builtin_return_address(0);
  Dl_info info;
  if (tv && tv->tv_sec == 1 && !tv->tv_usec && dladdr(pc, &info) &&
      (uintptr_t)pc - (uintptr_t)info.dli_fbase == 0x2ffdc &&
      strstr(info.dli_fname, "libxrlinux_codec.so")) {
    tv->tv_sec = 0;
    tv->tv_usec = xreal_game == GAME_H264 ? 3000 : 40000;
  }
  return real(n, r, w, e, tv);
}
