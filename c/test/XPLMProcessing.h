#include "XPLMDefs.h"
typedef float (*XPLMFlightLoop_f)(float,float,int,void*);
enum { xplm_FlightLoop_Phase_BeforeFlightModel = 0, xplm_FlightLoop_Phase_AfterFlightModel = 1 };
typedef struct { int structSize; int phase; XPLMFlightLoop_f callbackFunc; void* refcon; } XPLMCreateFlightLoop_t;
void XPLMRegisterFlightLoopCallback(XPLMFlightLoop_f,float,void*); void XPLMUnregisterFlightLoopCallback(XPLMFlightLoop_f,void*);
XPLMFlightLoopID XPLMCreateFlightLoop(XPLMCreateFlightLoop_t*); void XPLMDestroyFlightLoop(XPLMFlightLoopID);
void XPLMScheduleFlightLoop(XPLMFlightLoopID,float,int);
