/* navaid-sim-bridge.xpl - X-Plane plugin that serves aircraft pose as JSON
 * over HTTP on port BRIDGE_PORT (2020 by default). Drop-in compatible
 * with python/navaid-sim-bridge.py - both serve the same wire format
 * defined in the repo-root schema.json.
 *
 * Architecture:
 *   - flight-loop callback (runs at ~10 Hz on X-Plane's main thread)
 *     reads datarefs into a `snapshot` struct under a mutex.
 *   - HTTP server thread (BSD sockets, single-threaded accept loop)
 *     reads the same struct under the mutex and serves JSON.
 *   - shutdown: XPluginStop closes the listen socket (which unblocks
 *     accept), signals the thread to exit, joins.
 *
 * The JSON wire format is defined in ../schema.json. CMake invokes
 * tools/gen_c_schema.py before compilation to generate schema.h with
 * the field names, format strings, and JSON template; the plugin's
 * format_json() is then a single snprintf using BRIDGE_JSON_TEMPLATE,
 * with no hand-maintained field-name string literals.
 *
 * No external HTTP library: the HTTP we accept is simple. GET / (any
 * path but /control) returns the pose JSON, as it always did.
 *
 * Instructor control (README "Control API"): GET /control reports what
 * can be changed; POST /control changes it -- put the aircraft somewhere,
 * set the weather, the time, fail a system, reset. Off until the user
 * ticks Plugins > navaid-sim-bridge > "Allow NavAid to control the sim" (kept in
 * Output/preferences/navaid-sim-bridge.prf): anyone on the network can reach
 * this port. X-Plane only lets a plugin place the aircraft or set the
 * weather from a flight loop, so the HTTP thread queues each command and
 * a before-flight-model loop applies it. The X-Plane 12.3 weather calls
 * and the placement calls are looked up with XPLMFindSymbol, so an older
 * X-Plane still loads the plugin and reports them as unavailable.
 */

#include "schema.h"   /* generated from ../schema.json by tools/gen_c_schema.py */

#include <XPLMPlugin.h>
#include <XPLMDataAccess.h>
#include <XPLMProcessing.h>
#include <XPLMUtilities.h>
#include <XPLMMenus.h>
#if defined(__has_include)
#  if __has_include(<XPLMWeather.h>)
#    include <XPLMWeather.h>
#    define BRIDGE_HAVE_WEATHER_H 1
#  endif
#endif

#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#ifndef PLUGIN_API
#define PLUGIN_API
#endif

#pragma GCC diagnostic ignored "-Wunused-parameter"

/* All configurable constants come from the generated schema.h, which
 * is built from ../schema.json. BRIDGE_PORT is the HTTP bind port;
 * BRIDGE_FALLBACK_<NAME> are the LLBG fallback values used when the sim
 * isn't ready (lat == lon == 0). */

/* ------- dataref handles, resolved in XPluginStart ------------------ */

static XPLMDataRef dr_lat;        /* sim/flightmodel/position/latitude            (double, deg) */
static XPLMDataRef dr_lon;        /* sim/flightmodel/position/longitude           (double, deg) */
static XPLMDataRef dr_elev_m;     /* sim/flightmodel/position/elevation           (double, m MSL) */
static XPLMDataRef dr_mag_psi;    /* sim/flightmodel/position/mag_psi             (float,  mag deg) */
static XPLMDataRef dr_mag_var;    /* sim/flightmodel/position/magnetic_variation  (float,  deg) */
static XPLMDataRef dr_theta;      /* sim/flightmodel/position/theta               (float,  pitch deg) */
static XPLMDataRef dr_phi;        /* sim/flightmodel/position/phi                 (float,  roll  deg) */
static XPLMDataRef dr_ias;        /* sim/flightmodel/position/indicated_airspeed  (float,  KIAS) */
static XPLMDataRef dr_vsi;        /* sim/flightmodel/position/vh_ind_fpm          (float,  fpm) */
static XPLMDataRef dr_wind_kt;    /* sim/cockpit2/gauges/indicators/wind_speed_kts        (float, kt) */
static XPLMDataRef dr_wind_dir;   /* sim/cockpit2/gauges/indicators/wind_heading_deg_mag  (float, deg mag) */
static XPLMDataRef dr_qnh;        /* sim/cockpit2/gauges/actuators/barometer_setting_in_hg_pilot (float, inHg) */

/* ------- shared snapshot, written by flight loop, read by HTTP ----- */

typedef struct {
    double latitude;
    double longitude;
    int    altitude;        /* feet, MSL */
    double heading;         /* mag deg */
    double variation;       /* mag var, deg */
    double pitch;           /* deg */
    double roll;            /* deg */
    double ias;             /* kt */
    int    vsi;             /* fpm */
    double wind_dir;        /* deg mag */
    double wind_speed;      /* kt */
    double qnh;             /* inHg */
    bool   sim_ready;       /* false when lat/lon are 0,0 (cold start) */
} snapshot_t;

static pthread_mutex_t snap_mu = PTHREAD_MUTEX_INITIALIZER;
static snapshot_t      snap;       /* protected by snap_mu */

/* ------- HTTP server thread state ---------------------------------- */

static int                listen_fd = -1;
static pthread_t          http_thread;
static atomic_bool        http_should_stop = ATOMIC_VAR_INIT(false);
static bool               http_thread_started = false;

/* Convert X-Plane meters to feet rounded to int. */
static int meters_to_ft(double m) { return (int)(m * 3.28084 + 0.5); }

/* ------- flight loop callback (X-Plane main thread, 10 Hz) --------- */

static float flight_loop_cb(float inElapsedSinceLastCall,
                            float inElapsedTimeSinceLastFlightLoop,
                            int   inCounter,
                            void* inRefcon)
{
    snapshot_t s;
    s.latitude   = XPLMGetDatad(dr_lat);
    s.longitude  = XPLMGetDatad(dr_lon);
    double el_m  = XPLMGetDatad(dr_elev_m);
    s.altitude   = meters_to_ft(el_m);
    s.heading    = XPLMGetDataf(dr_mag_psi);
    s.variation  = XPLMGetDataf(dr_mag_var);
    s.pitch      = XPLMGetDataf(dr_theta);
    s.roll       = XPLMGetDataf(dr_phi);
    s.ias        = XPLMGetDataf(dr_ias);
    s.vsi        = (int)(XPLMGetDataf(dr_vsi) + 0.5);
    s.wind_dir   = XPLMGetDataf(dr_wind_dir);
    s.wind_speed = XPLMGetDataf(dr_wind_kt);
    s.qnh        = XPLMGetDataf(dr_qnh);
    s.sim_ready  = !(s.latitude == 0.0 && s.longitude == 0.0);
    if (!s.sim_ready) {
        s.latitude  = BRIDGE_FALLBACK_LATITUDE;
        s.longitude = BRIDGE_FALLBACK_LONGITUDE;
        s.altitude  = BRIDGE_FALLBACK_ALTITUDE;
        s.heading   = BRIDGE_FALLBACK_HEADING;
    }

    pthread_mutex_lock(&snap_mu);
    snap = s;
    pthread_mutex_unlock(&snap_mu);

    return 0.1f;  /* re-arm at 10 Hz */
}

/* ------- instructor control ----------------------------------------- */

/* The weather report X-Plane 12.3+ takes (XPLMWeather.h). When the SDK
 * in use predates that header, the same layout is declared here -- the
 * fields and their order as the SDK documents them. structSize tells
 * X-Plane which version of the struct it was given. */
#ifdef BRIDGE_HAVE_WEATHER_H
typedef XPLMWeatherInfo_t wx_info_t;
#else
typedef struct { float alt_msl, speed, direction, gust_speed, shear, turbulence; } wx_wind_t;
typedef struct { float cloud_type, coverage, alt_top, alt_base; } wx_cloud_t;
typedef struct {
    int   structSize;
    float temperature_alt, dewpoint_alt, pressure_alt, precip_rate_alt,
          wind_dir_alt, wind_spd_alt, turbulence_alt, wave_height, wave_length;
    int   wave_dir;
    float wave_speed, visibility, precip_rate, thermal_climb, pressure_sl;
    wx_wind_t  wind_layers[13];
    wx_cloud_t cloud_layers[3];
    float temp_layers[13], dewp_layers[13];
    float troposphere_alt, troposphere_temp, age, radius_nm, max_altitude_msl_ft;
} wx_info_t;
#endif
#define WX_WIND_LAYERS  13
#define WX_CLOUD_LAYERS 3
#define WX_TEMP_UNDEFINED (-274.0f)

typedef void (*place_loc_fn)(double, double, float, float, float);
typedef void (*place_apt_fn)(const char*);
typedef void (*wx_begin_fn)(void);
typedef void (*wx_end_fn)(int, int);
typedef void (*wx_set_fn)(double, double, double, wx_info_t*);
static place_loc_fn fn_place_loc;
static place_apt_fn fn_place_apt;
static wx_begin_fn  fn_wx_begin;
static wx_end_fn    fn_wx_end;
static wx_set_fn    fn_wx_set;

static XPLMDataRef dr_y_agl;      /* sim/flightmodel/position/y_agl   (float, m)        */
static XPLMDataRef dr_zulu_sec;   /* sim/time/zulu_time_sec           (float, s, write) */
static XPLMDataRef dr_date_days;  /* sim/time/local_date_days         (int, write)      */

/* Failures NavAid can switch: an item and the failure datarefs it sets
 * (0 = working, 6 = inoperative now). An item is offered when its first
 * dataref exists in this X-Plane; the rest are set when they exist. */
#define FAIL_MAX_REFS 4
static const struct { const char* item; const char* refs[FAIL_MAX_REFS]; } FAILS[] = {
    { "engine",     { "sim/operation/failures/rel_engfai0" } },
    { "vacuum",     { "sim/operation/failures/rel_vacuum" } },
    { "pitot",      { "sim/operation/failures/rel_pitot" } },
    { "static",     { "sim/operation/failures/rel_static" } },
    { "gps",        { "sim/operation/failures/rel_g_gps" } },
    { "radios",     { "sim/operation/failures/rel_com1", "sim/operation/failures/rel_com2",
                      "sim/operation/failures/rel_nav1", "sim/operation/failures/rel_nav2" } },
    { "electrical", { "sim/operation/failures/rel_genera0" } },
};
#define FAIL_COUNT ((int)(sizeof FAILS / sizeof FAILS[0]))
#define FAIL_NOW 6
static XPLMDataRef fail_refs[FAIL_COUNT][FAIL_MAX_REFS];

/* What the HTTP thread may read: written by the control flight loop. */
typedef struct {
    bool   allow;                   /* the menu tick */
    bool   failed[FAIL_COUNT];
    bool   weather_set;             /* our weather report is in force */
    double zulu_sec;
} control_state_t;
static control_state_t ctl;         /* protected by snap_mu */

typedef enum { OP_PLACE, OP_AIRPORT, OP_WEATHER, OP_TIME, OP_FAIL, OP_RESET } op_t;
typedef struct {
    op_t   op;
    double lat, lon, alt_ft, hdg_true, kt;              /* place */
    char   icao[8];                                     /* airport */
    double wind_dir, wind_kt, gust_kt, vis_m, qnh_hpa, temp_c,
           cloud_cover, cloud_base_ft, cloud_top_ft, radius_nm;   /* weather */
    double zulu_sec; int day;                           /* time (day < 0: keep) */
    int    fail; bool on;                               /* fail */
} cmd_t;

#define CMD_QUEUE 16
static cmd_t queue[CMD_QUEUE];
static int   q_head, q_len;         /* protected by snap_mu */

static bool enqueue(const cmd_t* c)
{
    bool ok = false;
    pthread_mutex_lock(&snap_mu);
    if (q_len < CMD_QUEUE) { queue[(q_head + q_len) % CMD_QUEUE] = *c; q_len++; ok = true; }
    pthread_mutex_unlock(&snap_mu);
    return ok;
}

static bool cap_fail(int i) { return fail_refs[i][0] != NULL; }

static void set_fail(int i, bool on)
{
    for (int k = 0; k < FAIL_MAX_REFS; k++) {
        XPLMDataRef r = fail_refs[i][k];
        if (!r) continue;
        if (XPLMGetDataRefTypes(r) & xplmType_Int) XPLMSetDatai(r, on ? FAIL_NOW : 0);
        else XPLMSetDataf(r, on ? (float)FAIL_NOW : 0.0f);
    }
}

static bool is_failed(int i)
{
    XPLMDataRef r = fail_refs[i][0];
    if (!r) return false;
    return (XPLMGetDataRefTypes(r) & xplmType_Int) ? XPLMGetDatai(r) == FAIL_NOW
                                                    : XPLMGetDataf(r) == (float)FAIL_NOW;
}

/* XPLMEndWeatherUpdate(..., now) applies wind, visibility and pressure at
 * once, but X-Plane builds clouds up over minutes. Regenerating the weather
 * redraws them from the current reports straight away. Absent in an
 * X-Plane without the command: the clouds then just take their time. */
static void redraw_clouds(void)
{
    static XPLMCommandRef regen;
    static bool looked;
    if (!looked) { regen = XPLMFindCommand("sim/operation/regen_weather"); looked = true; }
    if (regen) XPLMCommandOnce(regen);
}

static void apply_weather(const cmd_t* c)
{
    double lat = XPLMGetDatad(dr_lat), lon = XPLMGetDatad(dr_lon);
    double ground_m = XPLMGetDatad(dr_elev_m) - (dr_y_agl ? XPLMGetDataf(dr_y_agl) : 0.0f);
    const double KT = 0.514444, FT = 0.3048;
    wx_info_t w;
    memset(&w, 0, sizeof w);
    w.structSize      = (int)sizeof w;
    w.temperature_alt = (float)c->temp_c;
    w.dewpoint_alt    = (float)(c->temp_c - 5.0);
    w.pressure_alt    = 0.0f;                         /* use pressure_sl */
    w.pressure_sl     = (float)(c->qnh_hpa * 100.0);
    w.visibility      = (float)c->vis_m;
    /* One wind from the ground up to 10,000 ft above it; the layers above
     * are left undefined, so X-Plane's own winds carry on there. */
    for (int k = 0; k < WX_WIND_LAYERS; k++) w.wind_layers[k].speed = -1.0f;
    for (int k = 0; k < 2; k++) {
        w.wind_layers[k].alt_msl    = (float)(ground_m + k * 10000.0 * FT);
        w.wind_layers[k].speed      = (float)(c->wind_kt * KT);
        w.wind_layers[k].direction  = (float)c->wind_dir;
        w.wind_layers[k].gust_speed = (float)((c->gust_kt > c->wind_kt ? c->gust_kt : c->wind_kt) * KT);
    }
    /* One cloud layer, or none (top == base marks a layer undefined). */
    if (c->cloud_cover > 0.0 && c->cloud_top_ft > c->cloud_base_ft) {
        w.cloud_layers[0].cloud_type = c->cloud_cover >= 0.75 ? 1.0f : 2.0f;  /* stratus : cumulus */
        w.cloud_layers[0].coverage   = (float)c->cloud_cover;
        w.cloud_layers[0].alt_base   = (float)(c->cloud_base_ft * FT);
        w.cloud_layers[0].alt_top    = (float)(c->cloud_top_ft * FT);
    }
    for (int k = 0; k < 13; k++) { w.temp_layers[k] = WX_TEMP_UNDEFINED; w.dewp_layers[k] = WX_TEMP_UNDEFINED; }
    w.age                 = 0.0f;
    w.radius_nm           = (float)(c->radius_nm > 0 ? c->radius_nm : 100.0);
    w.max_altitude_msl_ft = 30000.0f;
    fn_wx_begin();
    fn_wx_set(lat, lon, ground_m, &w);
    fn_wx_end(0 /* replace our earlier report */, 1 /* now */);
    redraw_clouds();
}

static void clear_weather(void)
{
    /* A non-incremental update with nothing in it erases every report this
     * plugin made: X-Plane's own weather is back. */
    fn_wx_begin();
    fn_wx_end(0, 1);
    redraw_clouds();
}

static void apply(const cmd_t* c)
{
    switch (c->op) {
    case OP_PLACE:
        fn_place_loc(c->lat, c->lon, (float)(c->alt_ft * 0.3048), (float)c->hdg_true,
                     (float)(c->kt * 0.514444));
        break;
    case OP_AIRPORT:
        fn_place_apt(c->icao);
        break;
    case OP_WEATHER:
        apply_weather(c);
        pthread_mutex_lock(&snap_mu); ctl.weather_set = true; pthread_mutex_unlock(&snap_mu);
        break;
    case OP_TIME:
        XPLMSetDataf(dr_zulu_sec, (float)c->zulu_sec);
        if (c->day >= 0 && dr_date_days) XPLMSetDatai(dr_date_days, c->day);
        break;
    case OP_FAIL:
        set_fail(c->fail, c->on);
        break;
    case OP_RESET:
        for (int i = 0; i < FAIL_COUNT; i++) if (cap_fail(i)) set_fail(i, false);
        if (fn_wx_begin && fn_wx_end) clear_weather();
        pthread_mutex_lock(&snap_mu); ctl.weather_set = false; pthread_mutex_unlock(&snap_mu);
        break;
    }
}

static float control_loop_cb(float since, float sinceLoop, int counter, void* ref)
{
    for (;;) {
        cmd_t c;
        bool have = false;
        pthread_mutex_lock(&snap_mu);
        if (q_len > 0) { c = queue[q_head]; q_head = (q_head + 1) % CMD_QUEUE; q_len--; have = true; }
        pthread_mutex_unlock(&snap_mu);
        if (!have) break;
        apply(&c);
    }
    bool failed[FAIL_COUNT];
    for (int i = 0; i < FAIL_COUNT; i++) failed[i] = is_failed(i);
    double z = dr_zulu_sec ? XPLMGetDataf(dr_zulu_sec) : 0.0;
    pthread_mutex_lock(&snap_mu);
    memcpy(ctl.failed, failed, sizeof failed);
    ctl.zulu_sec = z;
    pthread_mutex_unlock(&snap_mu);
    return 0.1f;
}
static XPLMFlightLoopID control_loop;

/* The menu tick, kept across runs in Output/preferences/navaid-sim-bridge.prf. */
static XPLMMenuID ctl_menu;
static void prefs_path(char* out, size_t cap)
{
    char p[1024] = "";
    XPLMGetPrefsPath(p);
    char* slash = strrchr(p, '/');
    if (slash) slash[1] = '\0'; else p[0] = '\0';
    snprintf(out, cap, "%snavaid-sim-bridge.prf", p);
}
static void allow_save(bool on)
{
    char path[1100];
    prefs_path(path, sizeof path);
    FILE* f = fopen(path, "w");
    if (f) { fprintf(f, "allow_control %d\n", on ? 1 : 0); fclose(f); }
}
static bool allow_load(void)
{
    char path[1100];
    prefs_path(path, sizeof path);
    FILE* f = fopen(path, "r");
    int v = 0;
    if (f) { if (fscanf(f, "allow_control %d", &v) != 1) v = 0; fclose(f); }
    return v == 1;
}
static void menu_cb(void* menuRef, void* itemRef)
{
    pthread_mutex_lock(&snap_mu);
    ctl.allow = !ctl.allow;
    bool on = ctl.allow;
    pthread_mutex_unlock(&snap_mu);
    XPLMCheckMenuItem(ctl_menu, 0, on ? xplm_Menu_Checked : xplm_Menu_Unchecked);
    allow_save(on);
}

/* --- tiny JSON readers for the flat command objects NavAid sends ---- */
static const char* jkey(const char* b, const char* key)
{
    char pat[48];
    snprintf(pat, sizeof pat, "\"%s\"", key);
    const char* p = strstr(b, pat);
    if (!p) return NULL;
    p += strlen(pat);
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (*p != ':') return NULL;
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    return p;
}
static bool jnum(const char* b, const char* key, double* out)
{
    const char* p = jkey(b, key);
    if (!p) return false;
    char* end;
    double v = strtod(p, &end);
    if (end == p) return false;
    *out = v;
    return true;
}
static double jnum_or(const char* b, const char* key, double dflt)
{
    double v;
    return jnum(b, key, &v) ? v : dflt;
}
static bool jstr(const char* b, const char* key, char* out, size_t cap)
{
    const char* p = jkey(b, key);
    if (!p || *p != '"') return false;
    p++;
    size_t n = 0;
    while (*p && *p != '"' && n + 1 < cap) out[n++] = *p++;
    out[n] = '\0';
    return *p == '"';
}
static bool jbool(const char* b, const char* key, bool* out)
{
    const char* p = jkey(b, key);
    if (!p) return false;
    if (!strncmp(p, "true", 4))  { *out = true;  return true; }
    if (!strncmp(p, "false", 5)) { *out = false; return true; }
    return false;
}

/* GET /control: what can be changed, and what is changed now. */
static int format_control(char* buf, size_t cap)
{
    control_state_t c;
    pthread_mutex_lock(&snap_mu);
    c = ctl;
    pthread_mutex_unlock(&snap_mu);
    bool wx = fn_wx_begin && fn_wx_end && fn_wx_set;
    int n = snprintf(buf, cap,
        "{\"control\":%s,\"api\":1,\"backend\":\"plugin\",\"caps\":{\"place\":%s,\"airport\":%s,"
        "\"weather\":%s,\"time\":%s,\"fail\":[",
        c.allow ? "true" : "false", fn_place_loc ? "true" : "false",
        fn_place_apt ? "true" : "false", wx ? "true" : "false", dr_zulu_sec ? "true" : "false");
    bool first = true;
    for (int i = 0; i < FAIL_COUNT && n < (int)cap; i++) if (cap_fail(i)) {
        n += snprintf(buf + n, cap - n, "%s\"%s\"", first ? "" : ",", FAILS[i].item);
        first = false;
    }
    n += snprintf(buf + n, cap - n, "]},\"failed\":[");
    first = true;
    for (int i = 0; i < FAIL_COUNT && n < (int)cap; i++) if (c.failed[i]) {
        n += snprintf(buf + n, cap - n, "%s\"%s\"", first ? "" : ",", FAILS[i].item);
        first = false;
    }
    n += snprintf(buf + n, cap - n, "],\"weather\":%s,\"zulu_sec\":%.0f}",
                  c.weather_set ? "true" : "false", c.zulu_sec);
    return n;
}

/* POST /control: one command. Returns the HTTP status; *err names a refusal. */
static int handle_command(const char* body, const char** err)
{
    pthread_mutex_lock(&snap_mu);
    bool allow = ctl.allow;
    pthread_mutex_unlock(&snap_mu);
    if (!allow) { *err = "control-off"; return 403; }
    char op[16];
    if (!jstr(body, "op", op, sizeof op)) { *err = "bad-request"; return 400; }
    cmd_t c;
    memset(&c, 0, sizeof c);
    if (!strcmp(op, "place")) {
        if (!fn_place_loc) { *err = "unsupported"; return 501; }
        if (!jnum(body, "lat", &c.lat) || !jnum(body, "lon", &c.lon) ||
            !jnum(body, "alt_ft", &c.alt_ft) || !jnum(body, "hdg_true", &c.hdg_true) ||
            c.lat < -90 || c.lat > 90 || c.lon < -180 || c.lon > 180) { *err = "bad-request"; return 400; }
        c.op = OP_PLACE;
        c.kt = jnum_or(body, "kt", 90);
    } else if (!strcmp(op, "airport")) {
        if (!fn_place_apt) { *err = "unsupported"; return 501; }
        if (!jstr(body, "icao", c.icao, sizeof c.icao) || !c.icao[0]) { *err = "bad-request"; return 400; }
        c.op = OP_AIRPORT;
    } else if (!strcmp(op, "weather")) {
        if (!(fn_wx_begin && fn_wx_end && fn_wx_set)) { *err = "unsupported"; return 501; }
        c.op            = OP_WEATHER;
        c.wind_dir      = jnum_or(body, "wind_dir_true", 0);
        c.wind_kt       = jnum_or(body, "wind_kt", 0);
        c.gust_kt       = jnum_or(body, "gust_kt", 0);
        c.vis_m         = jnum_or(body, "vis_m", 10000);
        c.qnh_hpa       = jnum_or(body, "qnh_hpa", 1013.25);
        c.temp_c        = jnum_or(body, "temp_c", 15);
        c.cloud_cover   = jnum_or(body, "cloud_cover", 0);
        c.cloud_base_ft = jnum_or(body, "cloud_base_ft", 0);
        c.cloud_top_ft  = jnum_or(body, "cloud_top_ft", c.cloud_base_ft + 2000);
        c.radius_nm     = jnum_or(body, "radius_nm", 100);
        if (c.qnh_hpa < 850 || c.qnh_hpa > 1100 || c.vis_m < 0) { *err = "bad-request"; return 400; }
    } else if (!strcmp(op, "time")) {
        if (!dr_zulu_sec) { *err = "unsupported"; return 501; }
        if (!jnum(body, "zulu_sec", &c.zulu_sec) || c.zulu_sec < 0 || c.zulu_sec >= 86400) {
            *err = "bad-request"; return 400;
        }
        c.op  = OP_TIME;
        c.day = (int)jnum_or(body, "day", -1);
    } else if (!strcmp(op, "fail")) {
        char item[24];
        if (!jstr(body, "item", item, sizeof item) || !jbool(body, "on", &c.on)) { *err = "bad-request"; return 400; }
        c.fail = -1;
        for (int i = 0; i < FAIL_COUNT; i++) if (!strcmp(item, FAILS[i].item)) c.fail = i;
        if (c.fail < 0) { *err = "bad-request"; return 400; }
        if (!cap_fail(c.fail)) { *err = "unsupported"; return 501; }
        c.op = OP_FAIL;
    } else if (!strcmp(op, "reset")) {
        c.op = OP_RESET;
    } else {
        *err = "bad-request"; return 400;
    }
    if (!enqueue(&c)) { *err = "busy"; return 503; }
    return 200;
}

static void control_start(void)
{
    fn_place_loc = (place_loc_fn)XPLMFindSymbol("XPLMPlaceUserAtLocation");
    fn_place_apt = (place_apt_fn)XPLMFindSymbol("XPLMPlaceUserAtAirport");
    fn_wx_begin  = (wx_begin_fn)XPLMFindSymbol("XPLMBeginWeatherUpdate");
    fn_wx_end    = (wx_end_fn)XPLMFindSymbol("XPLMEndWeatherUpdate");
    fn_wx_set    = (wx_set_fn)XPLMFindSymbol("XPLMSetWeatherAtLocation");
    dr_y_agl     = XPLMFindDataRef("sim/flightmodel/position/y_agl");
    dr_zulu_sec  = XPLMFindDataRef("sim/time/zulu_time_sec");
    dr_date_days = XPLMFindDataRef("sim/time/local_date_days");
    for (int i = 0; i < FAIL_COUNT; i++)
        for (int k = 0; k < FAIL_MAX_REFS; k++)
            fail_refs[i][k] = FAILS[i].refs[k] ? XPLMFindDataRef(FAILS[i].refs[k]) : NULL;

    ctl.allow = allow_load();
    XPLMMenuID plugins = XPLMFindPluginsMenu();
    int idx = XPLMAppendMenuItem(plugins, "navaid-sim-bridge", NULL, 0);
    ctl_menu = XPLMCreateMenu("navaid-sim-bridge", plugins, idx, menu_cb, NULL);
    XPLMAppendMenuItem(ctl_menu, "Allow NavAid to control the sim", NULL, 0);
    XPLMCheckMenuItem(ctl_menu, 0, ctl.allow ? xplm_Menu_Checked : xplm_Menu_Unchecked);

    XPLMCreateFlightLoop_t fl = { sizeof fl, xplm_FlightLoop_Phase_BeforeFlightModel, control_loop_cb, NULL };
    control_loop = XPLMCreateFlightLoop(&fl);
    XPLMScheduleFlightLoop(control_loop, -1.0f, 1);

    char msg[256];
    snprintf(msg, sizeof msg, "navaid-sim-bridge: control %s (place %s, weather %s)\n",
             ctl.allow ? "allowed" : "off -- Plugins > navaid-sim-bridge to allow",
             fn_place_loc ? "yes" : "no", (fn_wx_begin && fn_wx_end && fn_wx_set) ? "yes" : "no");
    XPLMDebugString(msg);
}

static void control_stop(void)
{
    if (control_loop) { XPLMDestroyFlightLoop(control_loop); control_loop = NULL; }
    if (ctl_menu) { XPLMDestroyMenu(ctl_menu); ctl_menu = NULL; }
}

/* ------- HTTP server thread ---------------------------------------- */

/* Format the current snapshot into a JSON body. Returns bytes written
 * (always < cap; truncated to cap-1 if it would overflow).
 *
 * The format string BRIDGE_JSON_TEMPLATE comes from the generated
 * schema.h; argument order MUST match the field order in
 * ../schema.json's "fields" array. If you reorder fields there, the
 * gen step regenerates the template, but you also have to reorder
 * the snprintf args here to keep their positional alignment with
 * the template's % conversions. (This is the one bit of manual
 * coupling that survives the codegen.) */
static int format_json(char* buf, size_t cap)
{
    snapshot_t s;
    pthread_mutex_lock(&snap_mu);
    s = snap;
    pthread_mutex_unlock(&snap_mu);

    return snprintf(buf, cap, BRIDGE_JSON_TEMPLATE,
        s.latitude,    /* latitude   */
        s.longitude,   /* longitude  */
        s.altitude,    /* altitude   */
        s.heading,     /* heading    */
        s.variation,   /* variation  */
        s.pitch,       /* pitch      */
        s.roll,        /* roll       */
        s.ias,         /* ias        */
        s.vsi,         /* vsi        */
        s.wind_dir,    /* wind_dir   */
        s.wind_speed,  /* wind_speed */
        s.qnh,         /* qnh        */
        s.sim_ready ? "true" : "false",  /* sim_ready */
        1.0                              /* speed_factor: X-Plane runs in real time */
    );
}

/* Read one request: the request line, the headers and, for a POST, its
 * body (Content-Length). Small and bounded -- a command is a few hundred
 * bytes. Returns the bytes read, or -1. */
static int read_request(int fd, char* buf, size_t cap, char** body_out)
{
    struct timeval tv = { 1, 0 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    size_t n = 0;
    *body_out = NULL;
    while (n + 1 < cap) {
        ssize_t r = recv(fd, buf + n, cap - 1 - n, 0);
        if (r <= 0) break;
        n += (size_t)r;
        buf[n] = '\0';
        char* end = strstr(buf, "\r\n\r\n");
        if (!end) continue;
        char* body = end + 4;
        long want = 0;
        char* cl = strstr(buf, "Content-Length:");
        if (!cl) cl = strstr(buf, "content-length:");
        if (cl && cl < end) want = strtol(cl + 15, NULL, 10);
        if (want < 0 || (size_t)want > cap) return -1;
        if ((long)(n - (size_t)(body - buf)) >= want) { *body_out = body; body[want] = '\0'; return (int)n; }
    }
    buf[n] = '\0';
    return n > 0 ? (int)n : -1;
}

static void respond(int fd, const char* status, const char* body)
{
    char hdr[512];
    int body_len = body ? (int)strlen(body) : 0;
    int hdr_len = snprintf(hdr, sizeof hdr,
        "HTTP/1.1 %s\r\n"
        "Content-Type: application/json\r\n"
        "Content-Length: %d\r\n"
        "Access-Control-Allow-Origin: *\r\n"
        "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
        "Access-Control-Allow-Headers: Content-Type\r\n"
        "Access-Control-Allow-Private-Network: true\r\n"
        "Cache-Control: no-store\r\n"
        "Connection: close\r\n"
        "\r\n",
        status, body_len);
    /* send() can short-write but for these tiny payloads it never does
     * in practice. Explicit MSG_NOSIGNAL avoids SIGPIPE if the client
     * closed early (e.g. iPad app polling, walked away). */
    (void)send(fd, hdr, hdr_len, MSG_NOSIGNAL);
    if (body_len) (void)send(fd, body, body_len, MSG_NOSIGNAL);
}

/* Serve one connection. GET /control and POST /control are the
 * instructor control; OPTIONS answers a browser's preflight; anything
 * else returns the pose JSON, as every GET always did. */
static void serve_one(int conn_fd)
{
    char req[4096];
    char* body = NULL;
    int n = read_request(conn_fd, req, sizeof req, &body);
    bool is_control = n > 0 && (strstr(req, " /control ") || strstr(req, " /control?"));
    char out[1024];

    if (n > 0 && !strncmp(req, "OPTIONS ", 8)) {
        respond(conn_fd, "204 No Content", NULL);
    } else if (n > 0 && !strncmp(req, "POST ", 5)) {
        if (!is_control) {
            respond(conn_fd, "404 Not Found", "{\"error\":\"not-found\"}");
        } else {
            const char* err = "bad-request";
            int code = body ? handle_command(body, &err) : 400;
            if (code == 200) respond(conn_fd, "200 OK", "{\"ok\":true}");
            else {
                snprintf(out, sizeof out, "{\"error\":\"%s\"}", err);
                respond(conn_fd, code == 403 ? "403 Forbidden" : code == 501 ? "501 Not Implemented"
                                 : code == 503 ? "503 Service Unavailable" : "400 Bad Request", out);
            }
        }
    } else if (is_control) {
        format_control(out, sizeof out);
        respond(conn_fd, "200 OK", out);
    } else {
        int body_len = format_json(out, sizeof out);
        if (body_len < 0 || body_len >= (int)sizeof out)
            snprintf(out, sizeof out, "{\"error\":\"format\"}");
        respond(conn_fd, "200 OK", out);
    }
    close(conn_fd);
}

static void* http_thread_main(void* arg)
{
    /* Block SIGPIPE on this thread for safety: closed-client writes
     * use MSG_NOSIGNAL above too, but belt-and-suspenders. */
    sigset_t mask;
    sigemptyset(&mask);
    sigaddset(&mask, SIGPIPE);
    pthread_sigmask(SIG_BLOCK, &mask, NULL);

    while (!atomic_load(&http_should_stop)) {
        struct sockaddr_in cli;
        socklen_t cli_len = sizeof cli;
        int conn = accept(listen_fd, (struct sockaddr*)&cli, &cli_len);
        if (conn < 0) {
            /* listen_fd was closed by XPluginStop -> accept returns
             * EBADF or EINVAL; both are normal shutdown signals. */
            if (errno == EBADF || errno == EINVAL || errno == EINTR)
                break;
            /* Transient error; brief backoff and retry. */
            usleep(50 * 1000);
            continue;
        }
        serve_one(conn);
    }
    return NULL;
}

/* Bring up the listen socket + thread. Returns 0 on success. */
static int http_start(void)
{
    listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd < 0) {
        XPLMDebugString("navaid-sim-bridge: socket() failed\n");
        return -1;
    }

    int one = 1;
    setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);

    struct sockaddr_in addr = {0};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);   /* 0.0.0.0 - reachable from LAN (iPad) */
    addr.sin_port        = htons(BRIDGE_PORT);

    if (bind(listen_fd, (struct sockaddr*)&addr, sizeof addr) < 0) {
        char msg[128];
        snprintf(msg, sizeof msg,
            "navaid-sim-bridge: bind(0.0.0.0:%d) failed: %s "
            "(is navaid-sim-bridge.py, or an old cvfr-bridge plugin, still running?)\n",
            BRIDGE_PORT, strerror(errno));
        XPLMDebugString(msg);
        close(listen_fd);
        listen_fd = -1;
        return -1;
    }

    if (listen(listen_fd, 8) < 0) {
        XPLMDebugString("navaid-sim-bridge: listen() failed\n");
        close(listen_fd);
        listen_fd = -1;
        return -1;
    }

    if (pthread_create(&http_thread, NULL, http_thread_main, NULL) != 0) {
        XPLMDebugString("navaid-sim-bridge: pthread_create failed\n");
        close(listen_fd);
        listen_fd = -1;
        return -1;
    }
    http_thread_started = true;

    char ok[128];
    snprintf(ok, sizeof ok,
        "navaid-sim-bridge: HTTP listening on http://0.0.0.0:%d/ (schema v%s)\n",
        BRIDGE_PORT, BRIDGE_SCHEMA_VERSION);
    XPLMDebugString(ok);
    return 0;
}

static void http_stop(void)
{
    atomic_store(&http_should_stop, true);
    if (listen_fd >= 0) {
        /* Closing the listen fd unblocks accept() in the worker. */
        shutdown(listen_fd, SHUT_RDWR);
        close(listen_fd);
        listen_fd = -1;
    }
    if (http_thread_started) {
        pthread_join(http_thread, NULL);
        http_thread_started = false;
    }
}

/* ------- X-Plane SDK lifecycle ------------------------------------- */

PLUGIN_API int XPluginStart(char* outName, char* outSig, char* outDesc)
{
    strcpy(outName, "navaid-sim-bridge");
    strcpy(outSig,  "navaid.sim.bridge");
    /* POSIX paths from XPLMGetPrefsPath on macOS too (the prefs file). */
    XPLMEnableFeature("XPLM_USE_NATIVE_PATHS", 1);
    snprintf(outDesc, 256,
        "Serves aircraft pose as JSON on http://localhost:%d/ (schema v%s) "
        "for the cvfr-map iPad/web app",
        BRIDGE_PORT, BRIDGE_SCHEMA_VERSION);

    dr_lat       = XPLMFindDataRef("sim/flightmodel/position/latitude");
    dr_lon       = XPLMFindDataRef("sim/flightmodel/position/longitude");
    dr_elev_m    = XPLMFindDataRef("sim/flightmodel/position/elevation");
    dr_mag_psi   = XPLMFindDataRef("sim/flightmodel/position/mag_psi");
    dr_mag_var   = XPLMFindDataRef("sim/flightmodel/position/magnetic_variation");
    dr_theta     = XPLMFindDataRef("sim/flightmodel/position/theta");
    dr_phi       = XPLMFindDataRef("sim/flightmodel/position/phi");
    dr_ias       = XPLMFindDataRef("sim/flightmodel/position/indicated_airspeed");
    dr_vsi       = XPLMFindDataRef("sim/flightmodel/position/vh_ind_fpm");
    dr_wind_kt   = XPLMFindDataRef("sim/cockpit2/gauges/indicators/wind_speed_kts");
    dr_wind_dir  = XPLMFindDataRef("sim/cockpit2/gauges/indicators/wind_heading_deg_mag");
    dr_qnh       = XPLMFindDataRef("sim/cockpit2/gauges/actuators/barometer_setting_in_hg_pilot");

    /* Conservative null-check: the position datarefs MUST exist on every
     * X-Plane build; the cockpit2 weather datarefs are X-Plane 11+ but
     * also universally present. If any are missing, refuse to load
     * cleanly so users see a single Log.txt error rather than a crash. */
    if (!(dr_lat && dr_lon && dr_elev_m && dr_mag_psi && dr_mag_var &&
          dr_theta && dr_phi && dr_ias && dr_vsi && dr_wind_kt &&
          dr_wind_dir && dr_qnh)) {
        XPLMDebugString("navaid-sim-bridge: required dataref missing; not loading\n");
        return 0;
    }

    if (http_start() != 0) {
        /* Bind failed (port busy?); plugin loads but inert. Keeps
         * X-Plane stable, user can fix the conflict and restart. */
        return 1;
    }

    XPLMRegisterFlightLoopCallback(flight_loop_cb, -1.0f, NULL);
    control_start();
    XPLMDebugString("navaid-sim-bridge: started\n");
    return 1;
}

PLUGIN_API void XPluginStop(void)
{
    XPLMUnregisterFlightLoopCallback(flight_loop_cb, NULL);
    http_stop();
    control_stop();
    XPLMDebugString("navaid-sim-bridge: stopped\n");
}

PLUGIN_API int  XPluginEnable(void)         { return 1; }
PLUGIN_API void XPluginDisable(void)        {}
PLUGIN_API void XPluginReceiveMessage(XPLMPluginID inFromWho,
                                      int inMsg, void* inParam) {}
