#ifdef PBL_SDK_3
/* pebble SDK doesn't define this by default */
/* copied from math.h */
# define M_PI           3.14159265358979323846  /* pi */
# define M_PI_2         1.57079632679489661923  /* pi/2 */

/* pebble SDK has a broken math functions */
#define sin(angle) sin_lookup_wrapper(angle)
#define cos(angle) cos_lookup_wrapper(angle)
#define tanf(angle) tanf_custom(angle)
#define atan2f(y, x) atan2approx(y, x)
#define sqrtf(number) fast_sqrt(number)
#define fmodf(x, y) fmodf_custom(x, y)
/* unmask the ifdef to compile these functions */
#define BROKEN_MATH

/* this contains off_t and size_t */
#include <stdio.h>
#else
/* the sys/types.h from pebble SDK causes a compile error */
#include <sys/types.h>
#endif

#define CEILING (0)
#define FLOOR (1)

#define SHADE_SUB (0x100)
#define SHADE_PARALLAX (0x200)

#define ACTION_NONE (0x00)
#define ACTION_WARP (0x01)
#define ACTION_WAYPOINT (0x02)

#define GET_ACTION(X) (X & 0xFF)

typedef struct __attribute__((packed)) __attribute__((aligned(1))) {
    unsigned short points;
    unsigned short matrix2x2s;
    unsigned short matrix3x2s;
    unsigned short walls;
    unsigned short lines;
    unsigned short flats;
    unsigned short sectors;
    unsigned short links;
    unsigned short views;
} Header;

typedef struct {
    float x, y;
} Point;

typedef struct {
    float xx, xy;
    float yx, yy;
} Matrix2x2;

typedef struct {
    float xx, xy, xz;
    float yx, yy, yz;
} Matrix3x2;

typedef struct Sector_s Sector;
typedef struct Line_s Line;

typedef struct {
    unsigned char texture;
    unsigned short shade;
    unsigned short bias;
    unsigned short transform;
} Wall;

typedef struct Line_s {
    unsigned short point;
    unsigned short sector;

    unsigned short wall[2];
} Line;

typedef struct {
    unsigned char texture;
    unsigned short shade;
    unsigned short bias;
    unsigned short transform;
} Flat;

typedef struct Sector_s {
    unsigned short firstline;
    unsigned char lines;

    float height[2];

    unsigned short flat[2];

    unsigned int action;
} Sector;

/* not so nice to be here because it's kinda private API but it doesn't mattter */
typedef struct __attribute__((packed)) __attribute__((aligned(1))) {
    unsigned short start;
    unsigned short pos;
    float angle;
    float startheight;

    float fov;
} View_data;

typedef struct {
    unsigned short start;
    Point pos;
    float angle;
    float startheight;
    float height;

    float fov;
} View;

typedef enum {
    SEL_POINT = 0,
    SEL_LINE,
    SEL_SECTOR
} SelectionTarget;

extern unsigned char mapnum;
extern int waypoint;

typedef int (* map_exists_t)(unsigned char number);
typedef int (* open_map_t)(unsigned char number);
typedef int (* read_map_t)(off_t offset, size_t length, void *data);
typedef void (* close_map_t)();

extern map_exists_t map_exists_p;
extern open_map_t open_map_p;
extern read_map_t read_map_p;
extern close_map_t close_map_p;

int engine_load(unsigned char number, unsigned char view);
void engine_render(unsigned char *pixels, int width, int height, int pitch
#ifdef EDITOR
                   , int hl_point, int hl_line, int hl_sector
                   , int sel_point, int sel_line, int sel_sector
                   , SelectionTarget target
#endif
        );
void engine_turn(float angle);
int engine_move(float x, float y);
void engine_step_waypoint();

#ifdef EDITOR
/* clipboard */
typedef struct {
    Point bias;
    Matrix3x2 transform;
    Wall wall;
} StoredWall;

typedef struct {
    Point bias;
    Matrix2x2 transform;
    Flat flat;
} StoredFlat;

void print_data();
void show_unreferenced(int clean);

int get_sector(unsigned int x, unsigned int y,
               unsigned int w, unsigned int h);
int get_line(unsigned int x, unsigned int y,
             unsigned int w, unsigned int h);
int get_point(unsigned int x, unsigned int y,
              unsigned int w, unsigned int h);

int get_prev_lindex(Sector *sector, int lindex);
int get_next_lindex(Sector *sector, int lindex);

void decode_waypoint(unsigned int action,
                     unsigned short *firstpoint,
                     unsigned int *count);
void decode_warp(unsigned int action,
                 unsigned char *map,
                 unsigned char *view);

int set_action_none(int sindex);
int set_action_warp(int sindex, unsigned char map, unsigned char view);
int set_action_waypoint(int sindex, float x, float y);
int add_waypoint(int sindex, float x, float y);
int delete_waypoint(int sindex, int index);
int set_waypoint(int sindex, int index);

int add_view(float x, float y, float angle, float startheight, float fov);
int delete_view(int index);
int set_view(int index);

int set_view_pos(float x, float y);
int set_view_sector(int sindex);

/* these shouldn't need to be accessible outside of editor mode */
extern Header h;
extern Point (*p)[];
extern Matrix2x2 (*m22)[];
extern Matrix3x2 (*m32)[];
extern Wall (*w)[];
extern Line (*l)[];
extern Flat (*f)[];
extern Sector (*s)[];
extern View_data (*vs)[];

void store_flat(StoredFlat *stored_flat, int sindex, int which);
int apply_stored_flat(StoredFlat *stored_flat, int sindex, int which);
void store_wall(StoredWall *stored_wall, int lindex, int which);
int apply_stored_wall(StoredWall *stored_wall, int lindex, int which);

int split_line(int sindex, int lindex);
int join_lines(int sindex, int pindex);
int set_sector_point(int pindex,
                     float x, float y);
int set_sector_point_unique(int sindex, int pindex,
                            float x, float y);
int set_line_texture(int lindex, int which,
                     unsigned char texture);
int set_line_shade(int lindex, int which,
                   unsigned short shade);
int set_line_bias(int lindex, int which,
                  float x, float y);
int set_line_transform(int lindex, int which,
                       float xx, float xy, float xz,
                       float yx, float yy, float yz);
int fix_line_transform(int sindex, int lindex, int which);
int split_sector(int sindex, int pindex1, int pindex2);
int join_sectors(int sindex, int lindex);
int link_sectors(int sindex, int lindex);
int unlink_sectors(int sindex, int lindex);
int solidify_sector(int sindex);
int set_sector_texture(int sindex, int which,
                       unsigned char texture);
int set_sector_shade(int sindex, int which,
                     unsigned short shade);
int set_sector_bias(int sindex, int which,
                    float x, float y);
int set_sector_transform(int sindex, int which,
                         float xx, float xy,
                         float yx, float yy);
int set_sector_height(int sindex, int which, float height);
void save_file();
#endif
 
float sin_lookup_wrapper(float angle);
float cos_lookup_wrapper(float angle);
float tanf_custom(float angle);
float atan2approx(float y,float x);
float fast_sqrt(float number);
float fmodf_custom(float x, float y);

extern View v;
