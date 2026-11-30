#ifndef FRAMEWORK_H
#define FRAMEWORK_H

#include <X11/Xlib.h>
#include <X11/keysym.h>
#include <GL/gl.h>
#include <GL/glx.h>
#include <GL/glu.h>

// Framework author: Gordon Griesel

class Image {
public:
    int width = 0, height = 0;
    unsigned char *data = nullptr;
    /// Free the CPU RGB pixel array owned by this framework image. Deleting a null buffer is safe.
    ~Image();
    /// Load an image through the supplied framework's legacy ImageMagick-to-PPM path, populate
    /// width/height/data, then delete the temporary PPM. An empty name leaves an empty image.
    Image(const char *fname);
};

class Global {
public:
    int xres, yres;
    GLfloat lightAmbient[4];
    GLfloat lightDiffuse[4];
    GLfloat lightSpecular[4];
    GLfloat lightPosition[4];
    /// Initialize window dimensions and warm directional-sun / ambient-fill parameters. The
    /// lightPosition name is inherited: w=0 makes xyz a direction toward the source, rather than a
    /// finite position.
    Global();
};

class X11_wrapper {
private:
    Display *dpy;
    Window win;
    GLXContext glc;
    Atom wmDelete;
public:
    /// Open the X display, select a depth-buffered double-buffered GLX visual, create/map the
    /// window and make its OpenGL context current. Register the window-manager close protocol.
    X11_wrapper(void);
    /// Destroy the X window and close its display connection at shutdown. Explicit scene/font
    /// cleanup must run earlier while the graphics context is still usable.
    ~X11_wrapper(void);
    /// Map the window and set its title to CMPS 3480 Project, preserving the supplied framework's
    /// window behavior.
    void set_title(void);
    /// Record the client width/height in global state without changing OpenGL matrices or
    /// allocating a new window.
    void setup_screen_res(const int w, const int h);
    /// Update stored client dimensions, the OpenGL viewport and the framework's temporary matrix
    /// state, then refresh the title. render() installs its perspective/view matrices for the next
    /// frame.
    void reshape_window(int width, int height);
    /// Handle ConfigureNotify events only; resize the viewport when reported dimensions differ from
    /// the stored client size. Other event types are ignored.
    void check_resize(XEvent *e);
    /// Query whether the X connection has queued events without consuming one.
    bool getXPending();
    /// Consume and return the next X event.
    XEvent getXNextEvent();
    /// Recognize the window manager's registered WM_DELETE_WINDOW client message. This requests a
    /// graceful exit through the normal cleanup path.
    bool close_requested(const XEvent& e) const;
    /// Clear/fill a 32-byte X11 key bitmap for continuous input. Leave it zero when this window
    /// lacks focus so background key presses do not move the character.
    void poll_keys(char keys[32]) const;
    /// Translate a keysym into a keycode and test its bit in a previously polled key bitmap.
    /// Unknown keysyms are treated as released.
    bool key_down(const char keys[32], KeySym key) const;
    /// Present the finished back buffer using GLX double buffering; the next frame draws into the
    /// other buffer.
    void swapBuffers();
};

extern Global g;
extern X11_wrapper x11;

/// Configure sky clear color, depth testing, smooth vertex shading, initial matrices and
/// fixed-function sun/ambient lighting. Vertex colors drive ambient/diffuse material response;
/// render() updates the world-space sun after the camera view.
void init_opengl(void);
/// Retain the supplied framework's mouse hook and saved coordinate placeholders. It performs no
/// character/camera action; this application uses keyboard controls.
void check_mouse(XEvent *e);
/// Handle discrete keyboard exit input. Continuous movement keys are polled separately each frame
/// so held input is independent of key-repeat events.
int check_keys(XEvent *e);

#endif

