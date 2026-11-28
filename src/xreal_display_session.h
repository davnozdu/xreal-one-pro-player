#ifndef XREAL_DISPLAY_SESSION_H
#define XREAL_DISPLAY_SESSION_H

#include <sys/types.h>

struct xreal_display_session {
    pid_t child;
    int control;
};

/* Darken the lenses and suppress an active DisplayPort input before playback. */
int xreal_display_session_start(struct xreal_display_session *session);
int xreal_display_session_stop(struct xreal_display_session *session);

#endif
