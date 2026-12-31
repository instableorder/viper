// Structures shared by the C++ renderer and its GLSL shaders (R5): the frame
// uniforms, the exposure state, the HUD segments and every pass's push
// constants are declared once here. C++ includes it through
// src/shader_types.hpp (namespace viper::render::gpu, with the layouts checked
// there); GLSL through common.glsl and the shaders that need one of the push
// blocks.
//
// Rules, so both languages lay a structure out the same way (std140 for the
// uniform block, std430 for buffers and push constants): only float, int,
// vec2, vec4 and mat4 members, vec4 and mat4 on 16-byte offsets, arrays with
// VIPER_ARRAY of structures whose size is a multiple of 16.
#ifndef VIPER_SHARED_H
#define VIPER_SHARED_H

#ifdef __cplusplus
#include <viper/render/math.hpp>

#include <array>

namespace viper::render::gpu {
using vec4 = float4;
using mat4 = float4x4;
struct alignas(8) vec2 {
    float x;
    float y;
};
#define VIPER_ARRAY(type, name, n) std::array<type, n> name
#else
#define VIPER_ARRAY(type, name, n) type name[n]
#endif

#define VIPER_MAX_VIEWS 2

struct ViewData {
    mat4 view_proj;    // camera-relative ECEF metres -> clip (reverse-Z, infinite far)
    mat4 cam_to_ecef;  // rotation: camera axes (x right, y down, z forward) -> ECEF
    vec4 fov;          // tangents: left, right, up, down
    vec4 eye_up;       // xyz geodetic up at the eye (ECEF), w eye height above ellipsoid (m)
    vec4 viewport;     // width, height, 1/width, 1/height (pixels of the scene target)
    // The eye in the cloud field (clouds::FieldEye): xy its place, zw from the anchor's axis.
    vec4 cloud_eye;
};

// Debug views that are drawn by the scene's own shaders.
#define VIPER_VIEW_PHOTOS 1.0f
#define VIPER_VIEW_LINES 2.0f
#define VIPER_VIEW_SIZES 3.0f

// Set 0 binding 0, every pipeline (std140).
struct FrameUniforms {
    VIPER_ARRAY(ViewData, views, VIPER_MAX_VIEWS);
    mat4 cockpit;  // cockpit model (body axes, metres from the design eye) -> camera-relative ECEF
    mat4 body_to_ecef;  // rotation, aircraft body axes (x fwd, y right, z down) -> ECEF
    vec4 sun_dir;       // ECEF unit vector to the sun, w = cos of the sun's angular radius
    vec4 sun_illum;  // rgb solar illuminance at the top of the atmosphere (lux), w how deep the low
                     // clouds are (m)
    vec4 atmo;       // x bottom radius km, y top radius km, z camera radius km, w haze range km
    vec4 hud_rect;   // HUD field: az min, az max, el min, el max (radians, body)
    vec4 hud_color;  // rgb, already exposed (does not follow the scene), w unused
    vec4 params;  // x a debug view (VIPER_VIEW_*), y view count, z terrain relief lighting, w mie
                  // scale
    vec4 ground_albedo;  // rgb albedo of the backdrop and the sphere beyond, w unused
    mat4 sky_frame;      // rotation ECEF -> sky frame at the reference eye (x towards the
                         // sun's azimuth, z geodetic up): mat3(sky_frame) * d
    vec4 cloud_east;   // xyz the cloud field's axes in ECEF (clouds::FieldFrame), w above 0: clouds
                       // shade the scene (cloud_shade.glsl); 1 less what those above 4 km take
                       // away of the light on the air
    vec4 cloud_north;  // w share of the light on the air that clouds up to 4 km take away
    vec4 cloud_sun;    // xyz unit vector to the sun in the field, w the clouds' base (m)
    // Mist (atmosphere.glsl): x of light, the share it takes over a km, for a short way, 0: there
    // is none, y up to which height it is that thick, z above which there is none (km above the
    // ellipsoid), w 1: the haze volume knows how much light the clouds leave the air, 2: and the
    // eye is under closed cloud.
    vec4 mist;
    // Of the light on the air (atmosphere.glsl): x what wide low clouds take away under them, y and
    // z the heights between which that ends (m), w what wide high ones take. None for an eye over
    // closed cloud.
    vec4 air_shade;
    // x how high the sun counts for the exposure at most, as the sine of its height. Heaps of cloud
    // show their sides, which a high sun lights no better than one half way up. y how many times as
    // bright it is between two closed decks (clouds::LightLeft). z 1: the light on the air
    // is not the same everywhere (air_places.glsl). The rest unused.
    vec4 cloud_look;
};

// The light that clouds leave the air at a place, and its mist (air_places.glsl; set 0 binding 10).
#define VIPER_PLACES 64  // along each side of the square: clouds::kPlaces
struct AirPlace {
    vec4 shade;  // FrameUniforms::air_shade
    vec4 mist;   // FrameUniforms::mist
    vec4 taken;  // x as FrameUniforms::cloud_north.w, yz veil_here in clouds_veils.glsl, w what
                 // middle clouds take
};

// Set 0 binding 5 (std430): written by exposure.comp at the end of a frame.
struct ExposureData {
    float pre_exposure;       // scene target value per cd/m2
    float ev100;              // exposure value the pre-exposure was made from
    float average_luminance;  // metered, cd/m2
    float initialised;        // 0 until the first metering: the next one snaps
};

// One HUD line (std430 storage buffer of hud.vert).
struct HudSegment {
    vec4 a;  // xyz unit direction (body), w unused
    vec4 b;
};

// Push constants, one structure per pipeline layout that uses them.
struct HudPush {
    int view;
    float line_px;  // half width of a line, pixels
    vec2 size;      // output, pixels
};

// One line of a cockpit display's picture (src/display_pass.hpp; std430
// storage buffer of display.vert), in the display image's pixels.
struct DisplaySegment {
    vec4 ab;      // xy start, zw end (pixels, x right, y down)
    vec4 colour;  // rgb linear (1: the display's full luminance), a unused
};

struct DisplayPush {
    vec2 size;      // the display image, pixels
    float line_px;  // half width of a line, pixels
    float pad;
};

// A model or placeholder cockpit surface that shows a display image
// (CockpitPush; ModelPush.display): the material table's texture slot and
// the display's luminance (cd/m2) for a texel of 1.
struct CockpitPush {
    int display;  // -1: none
    float display_luminance;
    float pad0;
    float pad1;
};

struct ResolvePush {
    int samples;
};

// Debug views (console: render view NAME), drawn by the tonemap pass.
#define VIPER_VIEW_FINAL 0
#define VIPER_VIEW_DEPTH 1
#define VIPER_VIEW_VELOCITY 2
#define VIPER_VIEW_LUMINANCE 3

struct TonemapPush {
    int layer;
    int view;          // VIPER_VIEW_*
    float near_plane;  // m (depth view)
    float pad;
};

// Terrain nodes and the backdrop share one pipeline layout. Nodes: xyz the
// terrain origin (where the nodes' level of detail was chosen) relative to
// the view's reference eye, w the skirt depth per metre of distance.
// Backdrop: xyz its origin relative to the reference eye, w its material.
struct TerrainPush {
    vec4 origin;
    vec4 anchor;  // nodes: xyz the runway anchor (TerrainRunway) relative to the terrain origin,
                  // w the mesh posts by which odd posts slide across the morph band (0: none)
};

// Terrain node mesh (terrain_lod.hpp): vertices are numbered on the finest
// grid over a node's tile, its posts row by row, then four skirts of one row
// each (north, south, west, east). The height texture holds 256 sample
// intervals and a border of one: 259 x 259 texels, texel i + 1 at sample
// coordinate i (0..256).
#define VIPER_TERRAIN_MESH_GRID 128
#define VIPER_TERRAIN_HEIGHT_SIZE 259

// Terrain shadow cache: per node 128 x 128 horizon elevation angles, stored
// 8-bit unorm over -0.2 .. 1.2 rad (about 0.3 degrees a step).
#define VIPER_TERRAIN_HORIZON_SIZE 128
#define VIPER_TERRAIN_HORIZON_MIN (-0.2)
#define VIPER_TERRAIN_HORIZON_SPAN 1.4

// One per resident node slot (set 1 binding 2, std430), written when the
// node is uploaded. The node's curved frame is a biquadratic patch through
// nine points on the ellipsoid at (u, v) = (i / 2, j / 2), u east, v south,
// index 3 j + i.
struct TerrainSlot {
    VIPER_ARRAY(vec4, frame, 9);  // xyz ellipsoid point, m from the node origin; w unused, but
                                  // frame[0].w ground metres per pixel of the imagery (0: none)
    VIPER_ARRAY(vec4, up, 9);     // xyz geodetic up at the same points; w unused, but up[0].w 1: a
                                  // runway may touch the node
    vec4 height;                  // x height of texel value 0 (m above the ellipsoid), y metres
                                  // per unit of the unorm texel, z skirt depth (m), w level
    vec4 detail;  // ground metres of the detail materials: xy at the node's north-west corner
                  // (east, south; modulo VIPER_TERRAIN_DETAIL_PERIOD), zw the node's size
};

// Detail materials (terrain plan PR 7): per node 64 x 64 surface classes
// (R8_UINT, set 1 binding 5), the material set's albedo (alpha height) and
// normal arrays (bindings 6 and 7), and this record (binding 8, std430).
// Ground coordinates wrap every VIPER_TERRAIN_DETAIL_PERIOD metres, so every
// material's repeat must divide it (build.py's repeats do; others show a
// seam every period).
#define VIPER_TERRAIN_CLASS_SIZE 64
#define VIPER_TERRAIN_DETAIL_PERIOD 1200.0
#define VIPER_TERRAIN_MAX_MATERIALS 16

// Runway markings (terrain plan PR 8), painted analytically in the terrain
// shader after the FAA layout (AC 150/5340-1M). Positions are relative to
// one anchor near the runways, passed per frame in TerrainPush.anchor, so
// they keep centimetres in float.
#define VIPER_TERRAIN_MAX_RUNWAYS 8
struct TerrainRunway {
    vec4 origin;  // xyz threshold 0 relative to the anchor (m), w length to threshold 1 (m)
    vec4 along;   // xyz unit vector from threshold 0 to threshold 1, w width (m)
    vec4 across;  // xyz unit vector to the right looking along, w unused
    vec4 ident;   // x number painted at threshold 0 (1..36), y its letter (0 none, 1 L, 2 C,
                  // 3 R), zw the same at threshold 1
};

struct TerrainDetail {
    vec4 info;  // x material count (0: no materials), y distance where they start to fade (m),
                // z where they are gone (m), w the slope material (-1: none)
    VIPER_ARRAY(vec4, classes, 4);  // material per surface class (4 i + c), -1: none
    VIPER_ARRAY(vec4, materials,
                VIPER_TERRAIN_MAX_MATERIALS);  // x repeats per metre, y mean height, z gloss
                                               // (0 matte .. 1 mirror), w unused
    VIPER_ARRAY(vec4, mean, VIPER_TERRAIN_MAX_MATERIALS);  // rgb mean albedo (linear), w unused
    vec4 runway_info;                                      // x runway count, yzw unused
    VIPER_ARRAY(TerrainRunway, runways, VIPER_TERRAIN_MAX_RUNWAYS);
};

// One per drawn node (set 1 binding 3, std430), rewritten every frame.
struct TerrainInstance {
    vec4 origin;         // xyz node origin relative to the terrain origin (m), w slot
    vec4 morph;          // x distance where the morph to the parent grid starts (m), y 1 / (end -
                         // start), 0 for a root (never morphs), z parent slot, w quadrant in the
                         // parent: x + 2 y of the child's position (0..3)
    vec4 albedo;         // where the node's albedo is: x albedo layer, y scale, zw offset (the
                         // layer's uv = node uv * y + zw; an ancestor's layer for nodes without
                         // imagery of their own); x < 0: layer -x - 1, also in the sharp albedo
    vec4 parent_albedo;  // the same for the parent (morph band)
};

// Models (row 16, src/model_pass.hpp): one record per material of every
// loaded model (set 1 binding 0, std430); texture fields are slots of the
// material table, -1 for none.
#define VIPER_ALPHA_OPAQUE 0
#define VIPER_ALPHA_MASK 1
#define VIPER_ALPHA_BLEND 2
struct ModelMaterial {
    vec4 base_color;  // linear rgb, a opacity
    vec4 emissive;    // rgb emitted luminance per unit (cd/m2 at exposure 1: see model.frag), w
                      // normal map scale
    vec4 params;      // x metallic, y roughness, z alpha cutoff, w alpha mode (VIPER_ALPHA_*)
    int base_tex;     // sRGB
    int mr_tex;       // glTF metal-rough: g roughness, b metallic
    int normal_tex;   // tangent-space normal
    int occlusion_tex;
    int emissive_tex;  // sRGB
    int pad0;
    int pad1;
    int pad2;
};

// One draw of a model node: the node's transform to camera-relative ECEF
// metres (rows of a 3 x 4 matrix) and its material.
struct ModelPush {
    vec4 row0;
    vec4 row1;
    vec4 row2;
    int material;
    int has_tangents;
    int display;              // disp_ nodes: the display image's texture slot, else -1
    float display_luminance;  // cd/m2 for a texel of 1
};

// The stress scene (src/stress_pass.hpp): a mesh pool with GPU culling and indirect
// draws. Instances and the cull parameters are in the scene frame (the anchor's
// tangent plane: x east, y north, z up, metres); the draw's push constants carry
// the scene's rotation to ECEF and its offset from the view's reference eye.
#define VIPER_STRESS_PLANES 6  // per eye: left, right, up, down, near, always inside
#define VIPER_STRESS_MAX_EYES 2
#define VIPER_STRESS_INSTANCED_SLOTS 8  // instanced meshes (one indirect draw each)
// The share of the size limit's distance over which a building sinks.
#define VIPER_STRESS_SIZE_FADE 0.25

// First what the cull looks at, the blocks (stress_blocks.hpp) and the instances of instanced
// meshes; then the blocks' members, which the vertices of a block name. A block has only what is
// marked with *.
struct StressInstance {  // set 1 binding 0 (std430)
    vec4 position;       // xyz scene frame, w uniform scale
    vec4 sphere;         // * xyz bounding sphere centre (scene frame), w radius
    vec4 orient;  // x cos(yaw), y sin(yaw) about up, * z size (m, the size limit's; 0: none),
                  // w 1: sinks into the ground near the size limit
    int mesh;     // * its row in the mesh table; none for a member
    int material;
    int instanced;  // * 1: the mesh is instanced (the cull's distance limit, before the mesh table)
    float height;   // * m above the ground, for the sun maps' smallest caster; 0: casts nothing
};

struct StressMesh {  // set 1 binding 1 (std430): the instanced meshes, then the blocks
    int first_index;
    int index_count;
    int vertex_offset;
    int slot;       // -1: a block (one draw if visible); else its instanced draw
    int list_base;  // instanced: where its visible instances start in the visible list
    int far_slot;   // the draw of its simpler mesh for small instances; -1: none
    int far_list_base;
    int pad0;
};

struct StressCull {                 // set 1 binding 2 (std430), one per frame in flight
    VIPER_ARRAY(vec4, planes, 12);  // eye e, plane k at 6 e + k: xyz inward unit normal, w offset
    vec4 eye;     // xyz the middle of the eyes (scene frame), w metres of distance per metre of
                  // an instance's size beyond which it takes its far mesh (0: never)
    vec4 limits;  // x unused, y distance limit of instanced meshes (m, 0: none), z the fraction
                  // of it over which an instance shrinks to nothing, w the size limit: metres of
                  // distance per metre of size (0: none)
    int instances;
    int eyes;
    int pad0;
    int pad1;
    VIPER_ARRAY(vec4, box, 4);  // SUN_CASTERS: the sides of the level's box, like planes
};

struct StressPush {
    vec4 row0;  // scene frame -> ECEF metres from the view's reference eye: rotation, offset in w
    vec4 row1;
    vec4 row2;
    int instanced;  // 1: the instance comes from the visible list
    int list_base;  // instanced draws: where this mesh's kept instances start in the visible list
    int pad1;
    int pad2;
};

// Sun shadows of the stress scene (src/stress_sun_maps.hpp, shaders/sun_visibility.glsl;
// the CPU form is stress_shadow.hpp). The cull of a level's casters is stress_cull.comp
// built with SUN_CASTERS: StressCull with limits.x the smallest building height, limits.y 1 if
// trees cast, and unless eyes is 0 only what is in the widened frusta or limits.z high.
#define VIPER_SUN_LEVELS 6
#define VIPER_SUN_USABLE_SHARE 0.4375  // of a level's width, from its centre
#define VIPER_SUN_BLEND_SHARE 0.25     // of a level that mixes with the next
#define VIPER_SUN_NORMAL_TEXELS 1.5    // bias along the normal's horizontal part

struct SunMapPush {
    vec4 box;  // xy the level's centre in the map plane, z 2 / width, w the lowest building (m)
    vec4 sun;  // xy map shift per metre of height, z height of depth 0, w depth per metre
    int instanced;  // as in StressPush
    int list_base;
    int pad1;
    int pad2;
};

struct SunShadow {  // set 0 binding 8 (std430), one per frame in flight
    vec4 row_x;     // map x per metre of ECEF position from the reference eye
    vec4 row_y;
    vec4 row_z;  // depth per metre, w the reference eye's depth
    vec4 east;   // xyz the scene frame's east in ECEF, w the depth bias
    vec4 north;  // xyz the same for north
    vec4 info;   // x first level, y level count, z fade, w strength on the ground
    VIPER_ARRAY(vec4, level, VIPER_SUN_LEVELS);  // xy reference eye from the centre in the
                                                 // map, z texel (m), w width (m)
};

// The clouds (src/clouds_weather_pass.hpp). The water in the air over a square that repeats is made
// of eddies, and stored where there may be cloud.
#define VIPER_CLOUDS_MAP_M 81920.0f  // the maps over the ground and of the veils repeat after this
#define VIPER_WEATHER_GROUND_SIZE \
    2048  // the maps of depth over the ground and of shade, over VIPER_CLOUDS_MAP_M
#define VIPER_WEATHER_TILE_M 40960.0f       // the square: half of VIPER_CLOUDS_MAP_M
#define VIPER_WEATHER_AIR_LOW_M 1000.0f     // the air reaches this far below the clouds' base
#define VIPER_WEATHER_AIR_OVER_M 500.0f     // and this far above the field
#define VIPER_WEATHER_FIELD_FLOOR_M 100.0f  // how far the field reaches below the base
#define VIPER_WEATHER_MARGIN 2         // layers more of the finest air than the field, on each side
#define VIPER_WEATHER_WATER_MOST 3.0f  // the most it holds (g/kg)
#define VIPER_WEATHER_SHAPE_WATER 1.6f  // and the most there is in a shape
#define VIPER_WEATHER_COLUMNS 256       // a side: where it is looked how wet the air is
#define VIPER_WEATHER_CLEAR_SIZE 512    // the map of clear air, in cells
#define VIPER_WEATHER_CLEAR_LAYERS 32
#define VIPER_WEATHER_SOFT_SIZE 512  // of the volume of thin soft cloud
#define VIPER_WEATHER_SOFT_LAYERS 128
#define VIPER_WEATHER_CLEAR_KINDS 2    // the way to cloud, and to moist air: one map over the other
#define VIPER_WEATHER_CLEAR_M 4000.0f  // it looks no farther
#define VIPER_WEATHER_LIGHT_SIZE 512
#define VIPER_WEATHER_LIGHT_LAYERS 64
#define VIPER_WEATHER_NOISE_VOXELS 16.0f  // the tile of the smallest eddies, in voxels of the field
#define VIPER_WEATHER_NOISE_SIZE 128
#define VIPER_WEATHER_NOISE_LEVELS 6

// The clouds around the aircraft, in boxes one in the other (clouds_boxes.h).
#define VIPER_BOXES 6
#define VIPER_BOX_SIZE 1024  // voxels along each side of a box
// Air that eddies have stirred, over one square: flat banks are cut out of it
// (clouds_boxes_stirred.comp). It was stirred for banks this deep (m), begins so far above their
// base and is so high.
#define VIPER_STIRRED_SIZE 1024
#define VIPER_STIRRED_LAYERS 48
#define VIPER_STIRRED_DEEP_M 500.0f
#define VIPER_STIRRED_LOW_M (-250.0f)
#define VIPER_STIRRED_HIGH_M 1250.0f
#define VIPER_BOX_WIDE_M 20480.0f  // the first; each other one is twice as wide as that before
#define VIPER_BOX_HIGH_M 5120.0f   // all are as high
#define VIPER_BOX_LAYERS 520       // of all of them (box_first)
#define VIPER_BOX_LIGHT_SIZE 256   // the volumes of light
#define VIPER_BOX_LIGHT_LAYERS 320
#define VIPER_BOX_CLEAR_SIZE 256    // the maps of clear air
#define VIPER_BOX_CLEAR_LAYERS 40   // of each box
#define VIPER_BOX_GROUND_SIZE 1024  // the maps of depth over the ground and of shade
// How far from the middle a box is used, over its width: what lies beyond is being made anew.
#define VIPER_BOX_USED 0.40f
#define VIPER_AROUND_M \
    655360.0f  // the widest: all noise repeats after that, and the map of the weather
#define VIPER_AROUND_SQUARES 16  // over VIPER_WEATHER_TILE_M

// The veils of ice over them (clouds_veils.glsl), a map for each over VIPER_CLOUDS_MAP_M.
#define VIPER_VEIL_CIRRUS 0
#define VIPER_VEIL_CIRROSTRATUS 1
#define VIPER_VEIL_CIRROCUMULUS 2
#define VIPER_VEILS 3
#define VIPER_VEIL_SIZE 4096
struct VeilPush {  // clouds_veil.comp; lengths over the map's
    int kind;
    int seed;
    float cover;  // share of the sky
    float bend;   // how much the wind meanders
    float trail;  // how far threads trail behind their heads
    float hook;   // and how far they turn aside on that way
    float head;   // how much denser than a thread its head is
    float gain;
};

// For all shaders that make the weather's clouds; each reads what it needs.
struct WeatherPush {
    vec4 to_sun;  // xyz unit vector in the field. In clouds_weather_store.comp instead: y how many
                  // storms there are, z how high they are (m), w how far all eddies together change
                  // the water, over the smallest ones
    vec4 cells;   // of the grid these eddies are laid on (m): x along the wind, y across, z high,
                  // w where it begins above the clouds' base
    vec4
        before;  // of the grid of the next larger ones: x where it begins, y how high it is (m),
                 // 0 if there are none. In clouds_weather_store.comp z: where the upper storey ends
    vec4 air;    // clouds_weather.glsl
    vec4 heaps;  // clouds_weather_store.comp: x how far apart the widest turrets of cumulus are,
                 // about (m), 0: there are none, y how high they grow over their radius, z how wet
                 // a place has to be for them, in spreads, w how far apart rows of them are (m)
    vec4 deck;   // clouds_weather_store.comp: x how far apart the rolls of a deck are (m), y how
                 // many times as long, z how far they stand out (m), 0: there are none
    vec4 surface;  // clouds_weather_store.comp, how far eddies change the water, over the
                   // narrowest: x those from 500 m up, y from 500 m to 2 km, z from 130 to 500 m
    vec4 upper;    // clouds_weather_store.comp, the upper storey: x its base above that of the low
                 // clouds, without what is left out, y how deep it is (m), z its share of the sky,
                 // w how far apart small heads are (m)
    float eddy_m;       // how wide the eddies are
    float drawn;        // and how many times as long along the wind
    float flat_m;       // how high they are where the air lies still
    float tall_m;       // and where clouds grow
    float flat_middle;  // eddy() in clouds_weather_eddies.comp, for each
    float tall_middle;
    float growth;     // share of the sky where clouds grow (clouds_weather_noise.glsl)
    float most_high;  // the most droplets there are in the upper storey (g/kg)
    float fray;       // how strong the next smaller eddies are, over these
    float dry;        // how much water the air could take up beyond what it holds at rest (g/kg)
    float dry_high;   // the same above lid_m, where the banks lie
    float lid_m;
    float
        crowded;  // clouds_weather_store.comp: 1: the low clouds are a closed field of congestus.
                  // clouds_weather_open.comp, clouds_weather_sun.comp: 1: they are stored as shapes
    float swell_m;  // clouds_weather_store.comp: how high the swells of a deck are (m)
    float wisps;  // clouds_weather_store.comp: how much of the moist air round sheets is thin torn
                  // cloud, 0..1
    int seed;
    int axis;        // clouds_weather_clear.comp; clouds_weather_eddies.comp: which size this is
    int first;       // the first layer to work on
    int upper_kind;  // clouds::Upper
    // Of the clouds around the aircraft only (clouds_boxes.h):
    int box;      // which one
    vec2 middle;  // of all of them, in the field (m)
    int from_x;   // the first cell to work on along the ground
    int from_y;
};

// The clouds passes (src/clouds_pass.hpp): what every eye shares. Each eye's
// own place in the field is in its ViewData.
struct CloudsPush {
    vec4 layer;  // x base height above the ellipsoid (m), y how high clouds reach over it (m), z
                 // how high over it the lowest begin (m), w 1: march pixels even in angle
                 // (march_to_ndc), 0: in the image
    float near_plane;   // m
    float march_width;  // march image width, pixels
    int samples;        // the most looks of a ray along its way
    float sharpen;      // the upsample: cubic_weights
    float blurs;   // how much less of the ground is sharp behind thin cloud than there is of it
    float bright;  // the look of the weather's clouds: clouds::Look
    float shade;
    float relief;
};
// The ray inspector (clouds_rays.glsl): what each ray did, in squares of VIPER_RAYS_WIDE rays, one
// for each image that is marched.
#define VIPER_RAYS_NEAR 0  // and 1 for the other eye
#define VIPER_RAYS_SHARED 2
#define VIPER_RAYS_FAR 3
#define VIPER_RAYS_IMAGES 4
#define VIPER_RAYS_WIDE 2048
#define VIPER_RAYS_BITS 10
// Totals of the near, the shared and the far march: rays, those that looked for cloud at all, their
// looks of each kind, how often the card did each (sixteenths), rays in a group; then how many rays
// took so many looks, in bins of VIPER_RAYS_BIN.
#define VIPER_RAYS_MARCHES 3
#define VIPER_RAYS_TOTALS 48
#define VIPER_RAYS_BINS_AT 16
#define VIPER_RAYS_BINS 32
#define VIPER_RAYS_BIN 16
// Where clouds are laid over the picture (clouds_tiles.comp, clouds_tiles.vert).
#define VIPER_CLOUDS_TILE 32    // pixels along each side of a tile of the picture
#define VIPER_CLOUDS_CELLS 128  // along each side of an image of clouds
#define VIPER_CELLS_SHARED \
    2  // the images: the near clouds of each eye, what both share, the far view
#define VIPER_CELLS_FAR 3
#define VIPER_HAS_NEAR 1u  // what a tile shows of them
#define VIPER_HAS_SHARED 2u
#define VIPER_HAS_FAR 4u

// The image of what lies behind the clouds (clouds_behind.frag): pixels of the scene to one of it.
#define VIPER_CLOUDS_BEHIND_APART 32

// The last frame of a view, for each eye (clouds_smooth.frag).
struct CloudsHistory {
    VIPER_ARRAY(mat4, to_last, VIPER_MAX_VIEWS);  // camera-relative ECEF -> the last camera's axes
    VIPER_ARRAY(vec4, fov, VIPER_MAX_VIEWS);      // the last camera's, as in ViewData
    vec4 keep;  // x how much of far clouds is kept from it, 0..1; the rest unused
};

// The far view of the clouds (clouds_far.glsl).
#define VIPER_CLOUDS_FAR_M 3500.0f  // where it begins
// In a headset both eyes share one picture of near clouds, too, from here on (m): 64 mm apart they
// see them a quarter of a pixel apart there, and less beyond.
#define VIPER_CLOUDS_SHARED_M 400.0f
#define VIPER_CLOUDS_FAR_APART 3  // the pixels marched in one frame lie this far apart, each way
struct CloudsFar {
    mat4 axes;  // rotation: its axes (x right, y down, z forward) -> ECEF
    mat4
        to_last;  // camera-relative ECEF -> its axes in the last frame, from where the eye was then
    vec4 shape;   // x half its angle, y its pixels along each side, z 1: there is a last frame,
                  // w half the angle in that
    vec4 turn;  // xy which of the pixels is marched in this frame, z how much of the last frames is
                // kept, w of light, the share that air takes over a metre that is about to be cloud
    VIPER_ARRAY(vec4, veils, VIPER_VEILS);  // clouds_veils.glsl
    vec4 air;                               // clouds_weather.glsl
    vec4 reach;  // of the weather's clouds: x none is drawn farther away than this (m), y from here
                 // on they fade, z clouds::lid_over, w 1: there may be veils under the eye
    mat4 shared_axes;   // rotation: the axes of the picture that both eyes share -> ECEF
    vec4 shared_edges;  // the angles to its left, upper, right and lower edge
};

// What clouds leave of the light on the ground (clouds_shade.comp).
struct CloudLightPush {
    vec4 layer;                             // as in CloudsPush
    VIPER_ARRAY(vec4, veils, VIPER_VEILS);  // clouds_veils.glsl
};

// A fire on the ground and its smoke (src/fire_pass.hpp; set 1 binding 1, std430), in the axes of
// fire_shape.h: where the wind blows to, left of that, and up.
#define VIPER_FIRE_BOXES 8
struct Fire {
    // xyz where the wind blows to (ECEF unit vector, level), w bend of the smoke's axis
    vec4 along;
    // xyz up (ECEF unit vector), w up to which height over the fire there is smoke (m)
    vec4 up;
    // x how wide it burns (m), y soot (0 pale .. 1 black), z the way after which all smoke has
    // thinned out (m), w another number for each fire, 0..1
    vec4 look;
    // How far billows have come along the axis (m, less whole SMOKE_REPEATS_M): x of smoke, y of
    // flames. z seconds, less whole SMOKE_SWAY_S, w unused
    vec4 moved;
    // The line its boxes lie along (fires::Boxes): x where the wind blows to, y up, zw unused
    vec4 line;
    // Two corners of each box: x along that line, y left of the wind, z over the line, w unused
    VIPER_ARRAY(vec4, low, VIPER_FIRE_BOXES);
    VIPER_ARRAY(vec4, high, VIPER_FIRE_BOXES);
};

struct FirePush {
    vec4 origin;  // xyz the fire, ECEF metres from the view's reference eye, w unused
    int fire;     // which one
    int pad0;
    int pad1;
    int pad2;
};

struct ExposurePush {
    float dt;            // s since the last frame
    float fixed_ev100;   // 0: automatic
    float compensation;  // EV, positive brighter
    float pad;
};

// Fixed samplers of the material table (set 2 binding 1).
#define VIPER_SAMPLER_LINEAR_REPEAT 0  // trilinear, anisotropic where available
#define VIPER_SAMPLER_LINEAR_CLAMP 1
#define VIPER_SAMPLER_NEAREST_CLAMP 2
#define VIPER_SAMPLER_COUNT 3

// One material record (set 2 binding 2, std430), by index. Texture fields
// are slots of the table's texture array, -1 for none.
struct Material {
    vec4 base_color;  // rgb albedo (multiplies the albedo texture), a unused
    int albedo;       // texture slot
    int normal;       // texture slot (tangent-space normal map)
    int sampler_id;   // VIPER_SAMPLER_*
    float pad;
};

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#endif
