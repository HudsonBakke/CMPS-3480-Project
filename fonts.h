#ifndef _FONTS_H_
#define _FONTS_H_

typedef struct t_rect {
	int left;
	int top;
	int right;
	int bot;
	int width;
	int height;
	int center;
	int centerx;
	int centery;
	//0-use texture maps  1-use gl_points in a loop
	int glpoints;
	int pt_size;
} Rect;
/// Query the supplied font archive's texture-state indicator (unused here).
extern int texState();
/// Allocate the supplied font atlas textures; requires a current OpenGL context.
extern void initialize_fonts(void);
/// Delete font atlas textures before the OpenGL context is destroyed.
extern void cleanup_fonts(void);
/**
 * Draw printf-style text using the supplied font archive's atlas textures.
 * @param r Mutable text-pen rectangle; initialize its left/bot/center fields.
 * @param ptsz Font-size selector understood by the provided library.
 * @param advance Vertical line advance in pixels.
 * @param cref Packed RGB text color (0x00RRGGBB).
 * @param fmt printf-style format string followed by matching optional arguments.
 * @pre initialize_fonts() has run; the caller supplies a 2D projection and enables texturing.
 */
extern void ggprint(Rect *r, int ptsz,
								int advance, int cref, const char *fmt, ...);
#endif //_FONTS_H_


