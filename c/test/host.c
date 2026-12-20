/* A stand-in X-Plane for testing plugin.c without the sim: datarefs are
 * plain variables, the SDK calls record what they were given, and the
 * flight loops are run by hand. Built and driven by run.sh. */
#define _GNU_SOURCE
#include "../plugin.c"
#include <assert.h>
#include <math.h>

typedef struct { const char* name; int type; double d; int i; } ref_t;
static ref_t refs[] = {
    {"sim/flightmodel/position/latitude", xplmType_Double, 32.18}, {"sim/flightmodel/position/longitude", xplmType_Double, 34.83},
    {"sim/flightmodel/position/elevation", xplmType_Double, 1000}, {"sim/flightmodel/position/mag_psi", xplmType_Float},
    {"sim/flightmodel/position/magnetic_variation", xplmType_Float, 5}, {"sim/flightmodel/position/theta", xplmType_Float},
    {"sim/flightmodel/position/phi", xplmType_Float}, {"sim/flightmodel/position/indicated_airspeed", xplmType_Float, 90},
    {"sim/flightmodel/position/vh_ind_fpm", xplmType_Float}, {"sim/cockpit2/gauges/indicators/wind_speed_kts", xplmType_Float},
    {"sim/cockpit2/gauges/indicators/wind_heading_deg_mag", xplmType_Float},
    {"sim/cockpit2/gauges/actuators/barometer_setting_in_hg_pilot", xplmType_Float, 29.92},
    {"sim/flightmodel/position/y_agl", xplmType_Float, 900}, {"sim/time/zulu_time_sec", xplmType_Float, 3600},
    {"sim/time/local_date_days", xplmType_Int, 10},
    {"sim/operation/failures/rel_engfai0", xplmType_Int}, {"sim/operation/failures/rel_vacuum", xplmType_Int},
    {"sim/operation/failures/rel_com1", xplmType_Int}, {"sim/operation/failures/rel_nav1", xplmType_Int},
    /* no pitot/static/gps/electrical/com2/nav2 in this "X-Plane": they must not be offered */
};
XPLMDataRef XPLMFindDataRef(const char* n) {
    for (size_t k = 0; k < sizeof refs / sizeof refs[0]; k++) if (!strcmp(refs[k].name, n)) return &refs[k];
    return NULL;
}
double XPLMGetDatad(XPLMDataRef r) { return ((ref_t*)r)->d; }
float  XPLMGetDataf(XPLMDataRef r) { return (float)((ref_t*)r)->d; }
int    XPLMGetDatai(XPLMDataRef r) { return ((ref_t*)r)->i; }
void   XPLMSetDatai(XPLMDataRef r, int v) { ((ref_t*)r)->i = v; }
void   XPLMSetDataf(XPLMDataRef r, float v) { ((ref_t*)r)->d = v; }
XPLMDataTypeID XPLMGetDataRefTypes(XPLMDataRef r) { return ((ref_t*)r)->type; }
static ref_t* R(const char* n) { return (ref_t*)XPLMFindDataRef(n); }

static double placed[5]; static int placed_n; static char apt[16];
static int wx_begun, wx_ended, wx_incremental, wx_set_n; static wx_info_t wx_last; static double wx_ground;
static void s_place(double a, double b, float c, float d, float e) { placed[0]=a; placed[1]=b; placed[2]=c; placed[3]=d; placed[4]=e; placed_n++; }
static void s_apt(const char* a) { snprintf(apt, sizeof apt, "%s", a); }
static void s_begin(void) { wx_begun++; }
static int wx_now; static void s_end(int inc, int now) { wx_ended++; wx_incremental = inc; wx_now = now; }
/* Commands: only the weather regeneration exists here; each run is counted. */
static int regen_n; static int regen_cmd;
XPLMCommandRef XPLMFindCommand(const char* n) { return strcmp(n, "sim/operation/regen_weather") == 0 ? (XPLMCommandRef)&regen_cmd : NULL; }
void XPLMCommandOnce(XPLMCommandRef c) { if (c == (XPLMCommandRef)&regen_cmd) regen_n++; }
static void s_set(double la, double lo, double g, wx_info_t* w) { wx_set_n++; wx_last = *w; wx_ground = g; (void)la; (void)lo; }
static int with_weather = 1;
void* XPLMFindSymbol(const char* n) {
    if (!strcmp(n, "XPLMPlaceUserAtLocation")) return (void*)s_place;
    if (!strcmp(n, "XPLMPlaceUserAtAirport")) return (void*)s_apt;
    if (!with_weather) return NULL;
    if (!strcmp(n, "XPLMBeginWeatherUpdate")) return (void*)s_begin;
    if (!strcmp(n, "XPLMEndWeatherUpdate")) return (void*)s_end;
    if (!strcmp(n, "XPLMSetWeatherAtLocation")) return (void*)s_set;
    return NULL;
}
static char prefs_dir[256];
void XPLMGetPrefsPath(char* out) { sprintf(out, "%s/Set X-Plane.prf", prefs_dir); }
void XPLMDebugString(const char* s) { fputs(s, stderr); }
void XPLMEnableFeature(const char* f, int on) {}
void XPLMRegisterFlightLoopCallback(XPLMFlightLoop_f f, float t, void* r) {}
void XPLMUnregisterFlightLoopCallback(XPLMFlightLoop_f f, void* r) {}
XPLMFlightLoopID XPLMCreateFlightLoop(XPLMCreateFlightLoop_t* p) { assert(p->phase == xplm_FlightLoop_Phase_BeforeFlightModel); return (void*)1; }
void XPLMDestroyFlightLoop(XPLMFlightLoopID id) {}
void XPLMScheduleFlightLoop(XPLMFlightLoopID id, float t, int rel) {}
XPLMMenuID XPLMFindPluginsMenu(void) { return (void*)1; }
int XPLMAppendMenuItem(XPLMMenuID m, const char* n, void* r, int x) { return 0; }
static XPLMMenuHandler_f menu_handler;
XPLMMenuID XPLMCreateMenu(const char* n, XPLMMenuID p, int i, XPLMMenuHandler_f h, void* r) { menu_handler = h; return (void*)2; }
static int checked;
void XPLMCheckMenuItem(XPLMMenuID m, int i, int c) { checked = c; }
void XPLMDestroyMenu(XPLMMenuID m) {}

/* Commands go over real HTTP to the plugin's own server thread. */
static int http(const char* method, const char* path, const char* body, char* out, size_t cap) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    struct sockaddr_in a = {0}; a.sin_family = AF_INET; a.sin_port = htons(BRIDGE_PORT); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    assert(connect(fd, (struct sockaddr*)&a, sizeof a) == 0);
    char req[2048];
    int n = snprintf(req, sizeof req, "%s %s HTTP/1.1\r\nHost: x\r\nContent-Type: text/plain\r\nContent-Length: %zu\r\n\r\n%s",
                     method, path, body ? strlen(body) : 0, body ? body : "");
    send(fd, req, n, 0);
    size_t got = 0; ssize_t r;
    while ((r = recv(fd, out + got, cap - 1 - got, 0)) > 0) got += r;
    out[got] = 0; close(fd);
    return atoi(out + 9);
}
#define EXPECT(c) do { if (!(c)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

int main(int argc, char** argv) {
    snprintf(prefs_dir, sizeof prefs_dir, "%s", argv[1]);
    char name[256], sig[256], desc[256], out[4096];
    EXPECT(XPluginStart(name, sig, desc) == 1);
    usleep(100000);
    flight_loop_cb(0, 0, 0, NULL);
    control_loop_cb(0, 0, 0, NULL);

    /* the pose still answers every GET, as before, now with speed_factor */
    EXPECT(http("GET", "/", NULL, out, sizeof out) == 200);
    EXPECT(strstr(out, "\"latitude\":32.180000") && strstr(out, "\"speed_factor\":1.0"));

    /* off until the menu says so: reported, and every command refused */
    EXPECT(http("GET", "/control", NULL, out, sizeof out) == 200);
    EXPECT(strstr(out, "\"control\":false") && strstr(out, "\"api\":1"));
    EXPECT(strstr(out, "\"fail\":[\"engine\",\"vacuum\",\"radios\"]"));   /* only what this X-Plane has */
    EXPECT(http("POST", "/control", "{\"op\":\"reset\"}", out, sizeof out) == 403);
    EXPECT(strstr(out, "control-off"));

    /* a browser's preflight gets the CORS + private-network answer */
    EXPECT(http("OPTIONS", "/control", NULL, out, sizeof out) == 204);
    EXPECT(strstr(out, "Access-Control-Allow-Private-Network: true") && strstr(out, "Allow-Methods: GET, POST, OPTIONS"));

    menu_handler(NULL, NULL);                     /* tick "Allow NavAid to control the sim" */
    EXPECT(checked == xplm_Menu_Checked);
    char pf[300]; snprintf(pf, sizeof pf, "%s/navaid-sim-bridge.prf", prefs_dir);
    FILE* f = fopen(pf, "r"); EXPECT(f); int v = -1; EXPECT(fscanf(f, "allow_control %d", &v) == 1 && v == 1); fclose(f);

    /* place: queued by the HTTP thread, applied in the before-flight-model loop, in SI units */
    EXPECT(http("POST", "/control", "{\"op\":\"place\",\"lat\":32.5,\"lon\":34.9,\"alt_ft\":3000,\"hdg_true\":95,\"kt\":100}", out, sizeof out) == 200);
    EXPECT(placed_n == 0);
    control_loop_cb(0, 0, 0, NULL);
    EXPECT(placed_n == 1 && placed[0] == 32.5 && placed[1] == 34.9);
    EXPECT(fabs(placed[2] - 914.4) < 0.1 && placed[3] == 95 && fabs(placed[4] - 51.44) < 0.01);
    EXPECT(http("POST", "/control", "{\"op\":\"place\",\"lat\":132.5,\"lon\":34.9,\"alt_ft\":3000,\"hdg_true\":95}", out, sizeof out) == 400);

    EXPECT(http("POST", "/control", "{\"op\":\"airport\",\"icao\":\"LLHZ\"}", out, sizeof out) == 200);
    control_loop_cb(0, 0, 0, NULL);
    EXPECT(!strcmp(apt, "LLHZ"));

    /* weather: one report around the aircraft, replacing our earlier one, applied at once */
    EXPECT(http("POST", "/control", "{\"op\":\"weather\",\"wind_dir_true\":270,\"wind_kt\":20,\"gust_kt\":30,\"vis_m\":3000,"
                "\"qnh_hpa\":1005,\"temp_c\":22,\"cloud_cover\":0.75,\"cloud_base_ft\":1500,\"cloud_top_ft\":4000}", out, sizeof out) == 200);
    control_loop_cb(0, 0, 0, NULL);
    EXPECT(wx_begun == 1 && wx_set_n == 1 && wx_ended == 1 && wx_incremental == 0 && wx_now == 1);
    /* the clouds redrawn now, not built up over minutes */
    EXPECT(regen_n == 1);
    EXPECT(wx_last.structSize == (int)sizeof(wx_info_t));
    EXPECT(fabs(wx_ground - 100) < 0.01);                              /* elevation 1000 m - 900 m AGL */
    EXPECT(fabs(wx_last.pressure_sl - 100500) < 1 && wx_last.visibility == 3000 && wx_last.temperature_alt == 22);
    EXPECT(wx_last.wind_layers[0].direction == 270 && fabs(wx_last.wind_layers[0].speed - 10.29) < 0.01);
    EXPECT(fabs(wx_last.wind_layers[0].gust_speed - 15.43) < 0.01 && wx_last.wind_layers[2].speed == -1);
    EXPECT(wx_last.cloud_layers[0].coverage == 0.75f && fabs(wx_last.cloud_layers[0].alt_base - 457.2) < 0.1);
    EXPECT(wx_last.cloud_layers[1].alt_top == wx_last.cloud_layers[1].alt_base);   /* undefined */
    EXPECT(wx_last.radius_nm == 100 && wx_last.temp_layers[0] == WX_TEMP_UNDEFINED);
    http("GET", "/control", NULL, out, sizeof out);
    EXPECT(strstr(out, "\"weather\":true"));

    /* time and failures */
    EXPECT(http("POST", "/control", "{\"op\":\"time\",\"zulu_sec\":50400,\"day\":100}", out, sizeof out) == 200);
    EXPECT(http("POST", "/control", "{\"op\":\"fail\",\"item\":\"radios\",\"on\":true}", out, sizeof out) == 200);
    EXPECT(http("POST", "/control", "{\"op\":\"fail\",\"item\":\"pitot\",\"on\":true}", out, sizeof out) == 501);
    EXPECT(http("POST", "/control", "{\"op\":\"fail\",\"item\":\"wings\",\"on\":true}", out, sizeof out) == 400);
    control_loop_cb(0, 0, 0, NULL);
    EXPECT(R("sim/time/zulu_time_sec")->d == 50400 && R("sim/time/local_date_days")->i == 100);
    EXPECT(R("sim/operation/failures/rel_com1")->i == 6 && R("sim/operation/failures/rel_nav1")->i == 6);
    http("GET", "/control", NULL, out, sizeof out);
    EXPECT(strstr(out, "\"failed\":[\"radios\"]") && strstr(out, "\"zulu_sec\":50400"));

    /* reset: every failure cleared, our weather erased */
    EXPECT(http("POST", "/control", "{\"op\":\"reset\"}", out, sizeof out) == 200);
    control_loop_cb(0, 0, 0, NULL);
    EXPECT(R("sim/operation/failures/rel_com1")->i == 0 && wx_ended == 2 && wx_set_n == 1);
    EXPECT(regen_n == 2);
    http("GET", "/control", NULL, out, sizeof out);
    EXPECT(strstr(out, "\"failed\":[]") && strstr(out, "\"weather\":false"));

    EXPECT(http("POST", "/control", "{\"op\":\"nope\"}", out, sizeof out) == 400);
    EXPECT(http("POST", "/elsewhere", "{}", out, sizeof out) == 404);
    XPluginStop();
    puts("plugin control: all checks passed");
    return 0;
}
