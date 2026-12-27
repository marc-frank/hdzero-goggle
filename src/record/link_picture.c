/* See link_picture.h. */
#include "link_picture.h"

#include <string.h>

#define BAR 160 /* pixels, at 1280 x 720 */

/* Where to look: so many pixels at each of these columns, in every ROW_STEPth row. */
#define SPOT      16
#define ROW_FIRST 24
#define ROW_STEP  48

/* The bars are generated, so they are not only dark but flat. A dark picture has noise. */
#define BAR_BRIGHTEST 24
#define BAR_UNEVEN    2
#define PICTURE_LIGHT 48 /* as bright as this in the middle: there is a picture, not black all over */

/* So many frames in a row have to say so. The link never draws into the bars, not even when it breaks up: whatever
   is there is the picture. Dark sides, though, may be the picture's own. */
#define FRAMES_FOR_PICTURE 3
#define FRAMES_FOR_BARS    30

typedef struct {
    int darkest, brightest;
} range;

static void widen(range *r, const uint8_t *pixels) {
    int i;

    for (i = 0; i < SPOT; i++) {
        if (pixels[i] < r->darkest)
            r->darkest = pixels[i];
        if (pixels[i] > r->brightest)
            r->brightest = pixels[i];
    }
}

bool link_picture_init(link_picture *p, int width, int height, int rows_sent) {
    memset(p, 0, sizeof *p);
    p->width = width;
    p->height = height;
    p->rows_sent = rows_sent;
    return rows_sent == height || (width == 1280 && height == 720 && rows_sent == 540);
}

bool link_picture_look(link_picture *p, const uint8_t *luma, int stride) {
    static const int beside[] = {8, 72, 136, 1280 - 136 - SPOT, 1280 - 72 - SPOT, 1280 - 8 - SPOT};
    static const int middle[] = {400, 632, 864};
    range sides = {255, 0}, centre = {255, 0};
    bool dark, says_otherwise;
    unsigned i;
    int y;

    if (p->width != 1280 || p->height != 720)
        return false; /* no bars known at other sizes */
    for (y = ROW_FIRST; y < p->height; y += ROW_STEP) {
        const uint8_t *row = luma + (size_t)y * (size_t)stride;

        for (i = 0; i < sizeof beside / sizeof beside[0]; i++)
            widen(&sides, row + beside[i]);
        for (i = 0; i < sizeof middle / sizeof middle[0]; i++)
            widen(&centre, row + middle[i]);
    }
    dark = sides.brightest <= BAR_BRIGHTEST && sides.brightest - sides.darkest <= BAR_UNEVEN;
    says_otherwise = p->bars ? !dark : dark && centre.brightest >= PICTURE_LIGHT;
    p->against = says_otherwise ? p->against + 1 : 0;
    if (p->against < (p->bars ? FRAMES_FOR_PICTURE : FRAMES_FOR_BARS))
        return false;
    p->bars = !p->bars;
    p->against = 0;
    return true;
}

link_area link_picture_area(const link_picture *p) {
    link_area a = {0, p->width, BK_AS_SENT, BK_AS_SENT};

    if (p->rows_sent != p->height)
        a.down = BK_4_FOR_3;
    if (p->width == 1920 && p->height == 1080)
        a.across = BK_3_FOR_2;
    else if (p->bars) {
        a.x = BAR;
        a.width = p->width - 2 * BAR;
        a.across = a.down; /* 4:3 as it was sent: the same both ways */
    } else if (p->width == 1280 && p->height == 720)
        a.across = BK_4_FOR_3;
    return a;
}
