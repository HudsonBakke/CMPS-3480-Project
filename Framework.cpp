// Framework author: Gordon Griesel

#include "Framework.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>

/**
 * Free the CPU RGB pixel array owned by this framework image. Deleting a null buffer is safe.
 */
Image::~Image()
{
    delete[] data;
}

/**
 * Load an image through the supplied framework's legacy ImageMagick-to-PPM path, populate
 * width/height/data, then delete the temporary PPM. An empty name leaves an empty image.
 * @pre fname is non-null; nonempty paths must be trusted, shell-safe, short filenames with a
 * three-character extension, as expected by the original framework.
 * @note This compatibility loader requires convert; the terrain's native P6 loader does not use it.
 *
 * @param fname Trusted source image filename, or an empty string for an empty image.
 */
Image::Image(const char *fname)
{
    if (fname[0] == '\0')
        return;
    char name[40];
    strcpy(name, fname);
    int slen = strlen(name);
    name[slen - 4] = '\0';
    char ppmname[80];
    sprintf(ppmname, "%s.ppm", name);
    char ts[100];
    sprintf(ts, "convert %s %s", fname, ppmname);
    system(ts);
    FILE *fpi = fopen(ppmname, "r");
    if (fpi) {
        char line[200];
        fgets(line, 200, fpi);
        fgets(line, 200, fpi);

        while (line[0] == '#' || strlen(line) < 2)
            fgets(line, 200, fpi);
        sscanf(line, "%i %i", &width, &height);
        fgets(line, 200, fpi);

        int n = width * height * 3;
        data = new unsigned char[n];
        for (int i = 0; i < n; i++)
            data[i] = fgetc(fpi);
        fclose(fpi);
    } else {
        printf("ERROR opening image: %s\n", ppmname);
        exit(0);
    }
    unlink(ppmname);
}

/**
 * Initialize window dimensions and warm directional-sun / ambient-fill parameters. The
 * lightPosition name is inherited: w=0 makes xyz a direction toward the source, rather than a
 * finite position.
 */
Global::Global()
{
    xres = 640;
    yres = 480;
    GLfloat la[] = { 0.10f, 0.11f, 0.12f, 1.0f };
    GLfloat ld[] = { 0.95f, 0.88f, 0.74f, 1.0f };
    GLfloat ls[] = { 0.28f, 0.25f, 0.20f, 1.0f };
    // w=0 means a source at infinity: xyz points TOWARD the sun, so all
    // vertices receive parallel rays and there is no distance attenuation.
    GLfloat lp[] = { -0.45f, 0.85f, 0.35f, 0.0f };
    memcpy(lightAmbient, la, sizeof(GLfloat) * 4);
    memcpy(lightDiffuse, ld, sizeof(GLfloat) * 4);
    memcpy(lightSpecular, ls, sizeof(GLfloat) * 4);
    memcpy(lightPosition, lp, sizeof(GLfloat) * 4);
}

/**
 * Open the X display, select a depth-buffered double-buffered GLX visual, create/map the window and
 * make its OpenGL context current. Register the window-manager close protocol.
 * @note Exits if the display or required visual is unavailable.
 */
X11_wrapper::X11_wrapper(void)
{
    GLint att[] = { GLX_RGBA, GLX_DEPTH_SIZE, 24, GLX_DOUBLEBUFFER, None };
    XSetWindowAttributes swa;
    setup_screen_res(640, 480);
    dpy = XOpenDisplay(NULL);
    if (dpy == NULL) {
        printf("\n\tcannot connect to X server\n\n");
        exit(EXIT_FAILURE);
    }
    Window root = DefaultRootWindow(dpy);
    XVisualInfo *vi = glXChooseVisual(dpy, 0, att);
    if (vi == NULL) {
        printf("\n\tno appropriate visual found\n\n");
        exit(EXIT_FAILURE);
    }
    Colormap cmap = XCreateColormap(dpy, root, vi->visual, AllocNone);
    swa.colormap = cmap;
    swa.event_mask = ExposureMask | KeyPressMask | KeyReleaseMask |
        StructureNotifyMask | SubstructureNotifyMask;
    win = XCreateWindow(dpy, root, 0, 0, g.xres, g.yres, 0,
        vi->depth, InputOutput, vi->visual,
        CWColormap | CWEventMask, &swa);
    wmDelete = XInternAtom(dpy, "WM_DELETE_WINDOW", False);
    XSetWMProtocols(dpy, win, &wmDelete, 1);
    set_title();
    glc = glXCreateContext(dpy, vi, NULL, GL_TRUE);
    glXMakeCurrent(dpy, win, glc);
}

/**
 * Destroy the X window and close its display connection at shutdown. Explicit scene/font cleanup
 * must run earlier while the graphics context is still usable.
 */
X11_wrapper::~X11_wrapper(void)
{
    XDestroyWindow(dpy, win);
    XCloseDisplay(dpy);
}

/**
 * Map the window and set its title to CMPS 3480 Project, preserving the supplied framework's window
 * behavior.
 */
void X11_wrapper::set_title(void)
{
    XMapWindow(dpy, win);
    XStoreName(dpy, win, "CMPS 3480 Project");
}

/**
 * Record the client width/height in global state without changing OpenGL matrices or allocating a
 * new window.
 *
 * @param w Client width in pixels.
 * @param h Client height in pixels.
 */
void X11_wrapper::setup_screen_res(const int w, const int h)
{
    g.xres = w;
    g.yres = h;
}

/**
 * Update stored client dimensions, the OpenGL viewport and the framework's temporary matrix state,
 * then refresh the title. render() installs its perspective/view matrices for the next frame.
 *
 * @param width Client width in pixels.
 * @param height Client height in pixels.
 */
void X11_wrapper::reshape_window(int width, int height)
{
    setup_screen_res(width, height);

    glViewport(0, 0, (GLint)width, (GLint)height);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glOrtho(0, g.xres, 0, g.yres, -1, 1);
    set_title();
}

/**
 * Handle ConfigureNotify events only; resize the viewport when reported dimensions differ from the
 * stored client size. Other event types are ignored.
 *
 * @param e X11 event to inspect; must be a valid pointer/reference.
 */
void X11_wrapper::check_resize(XEvent *e)
{
    if (e->type != ConfigureNotify)
        return;
    XConfigureEvent xce = e->xconfigure;
    if (xce.width != g.xres || xce.height != g.yres) {
        reshape_window(xce.width, xce.height);
    }
}

/**
 * Query whether the X connection has queued events without consuming one.
 * @return True if at least one event is waiting.
 */
bool X11_wrapper::getXPending()
{
    return XPending(dpy);
}

/**
 * Consume and return the next X event.
 * @pre Normally called after getXPending(); otherwise XNextEvent may block.
 * @return The next event, by value.
 */
XEvent X11_wrapper::getXNextEvent()
{
    XEvent e;
    XNextEvent(dpy, &e);
    return e;
}

/**
 * Recognize the window manager's registered WM_DELETE_WINDOW client message. This requests a
 * graceful exit through the normal cleanup path.
 *
 * @param e X11 event to inspect; must be a valid pointer/reference.
 * @return True for a window-close request, false otherwise.
 */
bool X11_wrapper::close_requested(const XEvent& e) const
{
    return e.type == ClientMessage &&
        static_cast<Atom>(e.xclient.data.l[0]) == wmDelete;
}

/**
 * Clear/fill a 32-byte X11 key bitmap for continuous input. Leave it zero when this window lacks
 * focus so background key presses do not move the character.
 *
 * @param keys 32-byte X11 key bitmap, output by poll_keys() or input to key_down().
 */
void X11_wrapper::poll_keys(char keys[32]) const
{
    Window focused;
    int revert;
    XGetInputFocus(dpy, &focused, &revert);
    memset(keys, 0, 32);
    if (focused == win)
        XQueryKeymap(dpy, keys);
}

/**
 * Translate a keysym into a keycode and test its bit in a previously polled key bitmap. Unknown
 * keysyms are treated as released.
 *
 * @param keys 32-byte X11 key bitmap, output by poll_keys() or input to key_down().
 * @param key X11 keysym identifying the requested physical control.
 * @return True while the requested key is held.
 */
bool X11_wrapper::key_down(const char keys[32], KeySym key) const
{
    KeyCode code = XKeysymToKeycode(dpy, key);
    return code != 0 && (keys[code / 8] & (1 << (code % 8)));
}

/**
 * Present the finished back buffer using GLX double buffering; the next frame draws into the other
 * buffer.
 */
void X11_wrapper::swapBuffers()
{
    glXSwapBuffers(dpy, win);
}

Global g;
X11_wrapper x11;

/**
 * Configure sky clear color, depth testing, smooth vertex shading, initial matrices and
 * fixed-function sun/ambient lighting. Vertex colors drive ambient/diffuse material response;
 * render() updates the world-space sun after the camera view.
 * @pre The X11 wrapper has made an OpenGL context current.
 */
void init_opengl(void)
{
    glClearColor(0.52f, 0.72f, 0.90f, 1.0f);
    glClearDepth(1.0);
    glDepthFunc(GL_LESS);
    glEnable(GL_DEPTH_TEST);
    glShadeModel(GL_SMOOTH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(45.0f, (GLfloat)g.xres / (GLfloat)g.yres, 0.1f, 100.0f);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    gluLookAt(0, 5, 10, 0, 0, 0, 0, 1, 0);

    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    glEnable(GL_COLOR_MATERIAL);
    // A cool, restrained ambient fill keeps unlit slopes legible while the
    // warmer directional diffuse light reveals their shape.
    const GLfloat skyAmbient[] = { 0.12f, 0.14f, 0.18f, 1.0f };
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, skyAmbient);
    glLightModeli(GL_LIGHT_MODEL_LOCAL_VIEWER, GL_TRUE);
    glEnable(GL_LIGHTING);
    glLightfv(GL_LIGHT0, GL_AMBIENT, g.lightAmbient);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, g.lightDiffuse);
    glLightfv(GL_LIGHT0, GL_SPECULAR, g.lightSpecular);
    glLightfv(GL_LIGHT0, GL_POSITION, g.lightPosition);
    glEnable(GL_LIGHT0);
}

/**
 * Retain the supplied framework's mouse hook and saved coordinate placeholders. It performs no
 * character/camera action; this application uses keyboard controls.
 *
 * @param e X11 event to inspect; must be a valid pointer/reference.
 */
void check_mouse(XEvent *e)
{
    static int savex = 0;
    static int savey = 0;
    if (e->type == ButtonRelease)
    {
        return;
    }
    if (e->type == ButtonPress)
    {
        if (e->xbutton.button == 1) {
        }
        if (e->xbutton.button == 3) {
        }
    }
    if (savex != e->xbutton.x || savey != e->xbutton.y)
    {
        savex = e->xbutton.x;
        savey = e->xbutton.y;
    }
}

/**
 * Handle discrete keyboard exit input. Continuous movement keys are polled separately each frame so
 * held input is independent of key-repeat events.
 *
 * @param e X11 event to inspect; must be a valid pointer/reference.
 * @return 1 for an Escape KeyPress, 0 otherwise.
 */
int check_keys(XEvent *e)
{
    if (e->type != KeyPress)
        return 0;
    int key = XLookupKeysym(&e->xkey, 0);
    switch (key)
    {
        case XK_Escape:
            return 1;
    }
    return 0;
}


