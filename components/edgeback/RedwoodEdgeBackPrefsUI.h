/*
 * RedwoodEdgeBackPrefsUI.h -- Pure public-UIKit EdgeBack Settings UI for Preferences.app.
 *
 * ZERO PrivateFrameworks static link dependencies, ZERO timers, activated ONLY in
 * com.apple.Preferences.
 */
#ifndef _RW_EDGEBACK_PREFS_UI_H_
#define _RW_EDGEBACK_PREFS_UI_H_

#import <UIKit/UIKit.h>

@interface RWEdgeBackSettingsViewController : UITableViewController
@end

void rw_edgeback_install_preferences_ui(void);

#endif /* _RW_EDGEBACK_PREFS_UI_H_ */
