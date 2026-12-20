#include "XPLMDefs.h"
typedef void (*XPLMMenuHandler_f)(void*,void*); enum { xplm_Menu_NoCheck, xplm_Menu_Unchecked, xplm_Menu_Checked };
XPLMMenuID XPLMFindPluginsMenu(void); int XPLMAppendMenuItem(XPLMMenuID,const char*,void*,int);
XPLMMenuID XPLMCreateMenu(const char*,XPLMMenuID,int,XPLMMenuHandler_f,void*); void XPLMCheckMenuItem(XPLMMenuID,int,int);
void XPLMDestroyMenu(XPLMMenuID);
