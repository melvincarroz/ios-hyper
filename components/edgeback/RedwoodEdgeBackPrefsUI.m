/*
 * RedwoodEdgeBackPrefsUI.m -- Pure public-UIKit EdgeBack Settings UI inside Preferences.app.
 *
 * Design:
 *   - Activated ONLY when mainBundle.bundleIdentifier == @"com.apple.Preferences".
 *   - ZERO PrivateFrameworks static links (all PSListController / PSSpecifier interaction
 *     is runtime-only via objc_getClass / objc_msgSend).
 *   - ZERO NSTimer / dispatch_source_set_timer / background threads.
 *   - Single native entry inside iOS 26 Preferences.app:
 *       hooks -[PSGGeneralController specifiers] and -[PSListController specifiers]
 *       to append a native "HakIOS 增强" group + "侧滑返回" link row in 设置 -> 通用.
 */
#import "RedwoodEdgeBackPrefsUI.h"

#import <CoreFoundation/CoreFoundation.h>
#import <Foundation/Foundation.h>
#import <notify.h>
#import <objc/message.h>
#import <objc/runtime.h>
#import <stdbool.h>
#import <stdint.h>

static NSString *const kRWEBCfDomain = @"com.redwood.edgeback";
static NSString *const kRWEBPlistPath = @"/var/mobile/Library/Preferences/com.redwood.edgeback.plist";
static const char *const kRWEBReloadNotify = "com.redwood.edgeback/reload";
static const char *const kRWEBTestBackNotify = "com.redwood.edgeback/test_back";

static NSString *const kRWEBGroupSpecID = @"RW_EDGEBACK_GROUP";
static NSString *const kRWEBLinkSpecID = @"RW_EDGEBACK_LINK";
static const void *const kRWEBSwitchKeyAssoc = &kRWEBSwitchKeyAssoc;

typedef NS_ENUM(NSInteger, RWEdgeBackRowKind) {
    RWEdgeBackRowKindSwitch = 0,
    RWEdgeBackRowKindChoice = 1,
    RWEdgeBackRowKindTestAction = 2,
    RWEdgeBackRowKindResetAction = 3,
};

@interface RWEdgeBackSettingItem : NSObject
@property (nonatomic, assign) RWEdgeBackRowKind kind;
@property (nonatomic, copy) NSString *key;
@property (nonatomic, copy) NSString *title;
@property (nonatomic, copy) NSArray<NSString *> *optionTitles;
@property (nonatomic, copy) NSArray<NSString *> *optionShortTitles;
@property (nonatomic, copy) NSArray<NSNumber *> *optionValues;
@property (nonatomic, assign) BOOL defaultBool;
@property (nonatomic, assign) NSInteger defaultInt;
@end

@implementation RWEdgeBackSettingItem

+ (instancetype)switchItemWithKey:(NSString *)key title:(NSString *)title defaultValue:(BOOL)defVal
{
    RWEdgeBackSettingItem *item = [[self alloc] init];
    item.kind = RWEdgeBackRowKindSwitch;
    item.key = key;
    item.title = title;
    item.defaultBool = defVal;
    return item;
}

+ (instancetype)choiceItemWithKey:(NSString *)key
                            title:(NSString *)title
                           titles:(NSArray<NSString *> *)titles
                      shortTitles:(NSArray<NSString *> *)shortTitles
                           values:(NSArray<NSNumber *> *)values
                     defaultValue:(NSInteger)defVal
{
    RWEdgeBackSettingItem *item = [[self alloc] init];
    item.kind = RWEdgeBackRowKindChoice;
    item.key = key;
    item.title = title;
    item.optionTitles = titles;
    item.optionShortTitles = shortTitles;
    item.optionValues = values;
    item.defaultInt = defVal;
    return item;
}

+ (instancetype)actionItemWithKind:(RWEdgeBackRowKind)kind title:(NSString *)title
{
    RWEdgeBackSettingItem *item = [[self alloc] init];
    item.kind = kind;
    item.title = title;
    return item;
}

@end

@interface RWEdgeBackSettingSection : NSObject
@property (nonatomic, copy) NSString *header;
@property (nonatomic, copy) NSString *footer;
@property (nonatomic, copy) NSArray<RWEdgeBackSettingItem *> *items;
@end

@implementation RWEdgeBackSettingSection

+ (instancetype)sectionWithHeader:(NSString *)header
                           footer:(NSString *)footer
                            items:(NSArray<RWEdgeBackSettingItem *> *)items
{
    RWEdgeBackSettingSection *sec = [[self alloc] init];
    sec.header = header;
    sec.footer = footer;
    sec.items = items;
    return sec;
}

@end

static NSArray<RWEdgeBackSettingSection *> *
rw_eb_build_schema(void)
{
    RWEdgeBackSettingSection *s0 = [RWEdgeBackSettingSection
        sectionWithHeader:@"基础设置"
                   footer:@"默认仅启用右侧边缘向左滑动触发系统返回，完整保留左侧边缘 iOS 原生左滑返回与侧边抽屉手势；亦可在下方实时切换为双侧触发（App 内轻量级层级识别，处于首页时侧滑可自动返回桌面，无需注销桌面）。"
                    items:@[
                        [RWEdgeBackSettingItem switchItemWithKey:@"enabled"
                                                           title:@"启用安卓侧滑返回"
                                                    defaultValue:YES],
                        [RWEdgeBackSettingItem switchItemWithKey:@"backToHomeAtRoot"
                                                           title:@"应用首页侧滑返回桌面"
                                                    defaultValue:YES],
                        [RWEdgeBackSettingItem choiceItemWithKey:@"edgeMode"
                                                           title:@"触发边缘"
                                                          titles:@[
                                                              @"双侧边缘 (左+右)",
                                                              @"仅右侧边缘 (推荐·保留左侧原生)",
                                                              @"仅左侧边缘"
                                                          ]
                                                     shortTitles:@[ @"双侧", @"仅右侧", @"仅左侧" ]
                                                          values:@[ @0, @1, @2 ]
                                                    defaultValue:1],
                        [RWEdgeBackSettingItem choiceItemWithKey:@"visualStyle"
                                                           title:@"视觉样式"
                                                          titles:@[
                                                              @"流光弧形 · 液态玻璃 (推荐)",
                                                              @"流光弧形 · 经典暗色",
                                                              @"悬浮胶囊 · 经典安卓"
                                                          ]
                                                     shortTitles:@[ @"液态玻璃", @"经典暗色", @"悬浮胶囊" ]
                                                          values:@[ @2, @0, @1 ]
                                                    defaultValue:2],
                    ]];

    RWEdgeBackSettingSection *s1 = [RWEdgeBackSettingSection
        sectionWithHeader:@"手感与震动"
                   footer:@"支持快速甩动提前触发、回撤滞回取消，以及内核级线性马达（AW86927）微震反馈。"
                    items:@[
                        [RWEdgeBackSettingItem choiceItemWithKey:@"sensitivity"
                                                           title:@"边缘触发宽度"
                                                          titles:@[
                                                              @"较窄 (22 pt)",
                                                              @"标准 (34 pt · 推荐)",
                                                              @"极宽 (40 pt · 戴壳易触发)"
                                                          ]
                                                     shortTitles:@[ @"较窄 22pt", @"标准 34pt", @"极宽 40pt" ]
                                                          values:@[ @0, @1, @2 ]
                                                    defaultValue:1],
                        [RWEdgeBackSettingItem choiceItemWithKey:@"dragDistance"
                                                           title:@"触发滑动距离"
                                                          titles:@[
                                                              @"轻快 (22 pt)",
                                                              @"标准 (28 pt · 推荐)",
                                                              @"防误触 (38 pt)"
                                                          ]
                                                     shortTitles:@[ @"轻快 22pt", @"标准 28pt", @"较长 38pt" ]
                                                          values:@[ @0, @1, @2 ]
                                                    defaultValue:1],
                        [RWEdgeBackSettingItem choiceItemWithKey:@"hapticStrength"
                                                           title:@"线性马达震动反馈"
                                                          titles:@[
                                                              @"关闭",
                                                              @"轻柔",
                                                              @"适中 (推荐)",
                                                              @"清脆"
                                                          ]
                                                     shortTitles:@[ @"关闭", @"轻柔", @"适中", @"清脆" ]
                                                          values:@[ @0, @1, @2, @3 ]
                                                    defaultValue:2],
                    ]];

    RWEdgeBackSettingSection *s2 = [RWEdgeBackSettingSection
        sectionWithHeader:@"防误触保护"
                   footer:@"在横屏游戏、控制中心及锁屏自动规避误触；应用内存在可返回的子页面、弹窗、搜索栏或网页历史时优先触发应用内返回，到达根页面后再自动退回桌面。可在 /private/var/hakios/edgeback_blacklist.txt 按 Bundle ID 排除指定 App。"
                    items:@[
                        [RWEdgeBackSettingItem choiceItemWithKey:@"landscapeMode"
                                                           title:@"横屏防误触模式"
                                                          titles:@[
                                                              @"横屏禁用侧滑",
                                                              @"二次滑动确认 (推荐)",
                                                              @"直接生效"
                                                          ]
                                                     shortTitles:@[ @"禁用", @"二次滑动", @"直接生效" ]
                                                          values:@[ @0, @1, @2 ]
                                                    defaultValue:1],
                        [RWEdgeBackSettingItem switchItemWithKey:@"disableOnHome"
                                                           title:@"主屏幕禁用侧滑"
                                                    defaultValue:YES],
                        [RWEdgeBackSettingItem switchItemWithKey:@"avoidKeyboard"
                                                           title:@"避开系统键盘 (聚焦/锁屏)"
                                                    defaultValue:YES],
                        [RWEdgeBackSettingItem choiceItemWithKey:@"bottomExclusion"
                                                           title:@"底部防误触保护区"
                                                          titles:@[
                                                              @"标准 (底部 12%·底栏区)",
                                                              @"加高 (底部 22%·避开底栏)",
                                                              @"键盘避让高度 (底部 40%·全 App 生效)"
                                                          ]
                                                     shortTitles:@[ @"标准 12%", @"加高 22%", @"键盘避让 40%" ]
                                                          values:@[ @0, @1, @2 ]
                                                    defaultValue:0],
                    ]];

    RWEdgeBackSettingSection *s3 = [RWEdgeBackSettingSection
        sectionWithHeader:@"测试与重置"
                   footer:@"点击“测试侧滑返回”将立即向内核发送一次模拟侧滑返回，可实时预览当前边缘样式、马达震动与返回效果。"
                    items:@[
                        [RWEdgeBackSettingItem actionItemWithKind:RWEdgeBackRowKindTestAction
                                                            title:@"测试侧滑返回"],
                        [RWEdgeBackSettingItem actionItemWithKind:RWEdgeBackRowKindResetAction
                                                            title:@"恢复默认设置"],
                    ]];

    return @[ s0, s1, s2, s3 ];
}

static id
rw_eb_read_pref_value(NSString *key, NSDictionary *fileFallback)
{
    id v = CFBridgingRelease(CFPreferencesCopyAppValue((__bridge CFStringRef)key,
                                                       (__bridge CFStringRef)kRWEBCfDomain));
    if (v != nil) {
        return v;
    }
    if ([fileFallback isKindOfClass:[NSDictionary class]]) {
        return fileFallback[key];
    }
    return nil;
}

static NSDictionary *
rw_eb_begin_pref_read(void)
{
    CFPreferencesAppSynchronize((__bridge CFStringRef)kRWEBCfDomain);
    NSDictionary *dict = [NSDictionary dictionaryWithContentsOfFile:kRWEBPlistPath];
    return [dict isKindOfClass:[NSDictionary class]] ? dict : nil;
}

static BOOL
rw_eb_read_bool_pref(RWEdgeBackSettingItem *item, NSDictionary *fallback)
{
    id v = rw_eb_read_pref_value(item.key, fallback);
    if ([v respondsToSelector:@selector(boolValue)]) {
        return [v boolValue];
    }
    return item.defaultBool;
}

static NSInteger
rw_eb_read_int_pref(RWEdgeBackSettingItem *item, NSDictionary *fallback)
{
    id v = rw_eb_read_pref_value(item.key, fallback);
    NSInteger val = [v respondsToSelector:@selector(integerValue)]
        ? [v integerValue] : item.defaultInt;
    for (NSNumber *candidate in item.optionValues) {
        if ([candidate integerValue] == val) {
            return val;
        }
    }
    return item.defaultInt;
}

static void
rw_eb_write_prefs_dict(NSDictionary<NSString *, id> *updates)
{
    if (updates.count == 0) {
        return;
    }
    [updates enumerateKeysAndObjectsUsingBlock:^(NSString *key, id val, BOOL *stop) {
        (void)stop;
        CFPreferencesSetAppValue((__bridge CFStringRef)key,
                                 (__bridge CFPropertyListRef)val,
                                 (__bridge CFStringRef)kRWEBCfDomain);
    }];
    (void)CFPreferencesAppSynchronize((__bridge CFStringRef)kRWEBCfDomain);

    NSDictionary *existing = [NSDictionary dictionaryWithContentsOfFile:kRWEBPlistPath];
    NSMutableDictionary *merged = [existing isKindOfClass:[NSDictionary class]]
        ? [existing mutableCopy] : [NSMutableDictionary dictionary];
    [merged addEntriesFromDictionary:updates];
    NSError *err = nil;
    NSData *plistData = [NSPropertyListSerialization
        dataWithPropertyList:merged
                      format:NSPropertyListBinaryFormat_v1_0
                     options:0
                       error:&err];
    if (plistData != nil && err == nil) {
        (void)[plistData writeToFile:kRWEBPlistPath atomically:YES];
    }
    notify_post(kRWEBReloadNotify);
}

static void
rw_eb_write_single_pref(NSString *key, id value)
{
    if (key.length == 0 || value == nil) {
        return;
    }
    rw_eb_write_prefs_dict(@{ key : value });
}

/* ============================================================================
 * Option Picker Sub-page (Pure UIKit UITableViewStyleInsetGrouped)
 * ==========================================================================*/
@interface RWEdgeBackOptionListViewController : UITableViewController
@property (nonatomic, strong) RWEdgeBackSettingItem *item;
@property (nonatomic, assign) NSInteger selectedValue;
@property (nonatomic, copy) void (^onChange)(NSInteger newValue);
@end

@implementation RWEdgeBackOptionListViewController

- (instancetype)initWithItem:(RWEdgeBackSettingItem *)item
               selectedValue:(NSInteger)selectedValue
                    onChange:(void (^)(NSInteger newValue))onChange
{
    self = [super initWithStyle:UITableViewStyleInsetGrouped];
    if (self) {
        _item = item;
        _selectedValue = selectedValue;
        _onChange = [onChange copy];
        self.title = item.title;
    }
    return self;
}

- (void)viewDidLoad
{
    [super viewDidLoad];
    self.navigationItem.largeTitleDisplayMode = UINavigationItemLargeTitleDisplayModeNever;
    self.tableView.estimatedRowHeight = 48.0;
    self.tableView.rowHeight = UITableViewAutomaticDimension;
}

- (NSInteger)numberOfSectionsInTableView:(UITableView *)tableView
{
    (void)tableView;
    return 1;
}

- (NSInteger)tableView:(UITableView *)tableView numberOfRowsInSection:(NSInteger)section
{
    (void)tableView;
    (void)section;
    return (NSInteger)self.item.optionTitles.count;
}

- (UITableViewCell *)tableView:(UITableView *)tableView cellForRowAtIndexPath:(NSIndexPath *)indexPath
{
    static NSString *const kCellID = @"RWEdgeBackOptionCell";
    UITableViewCell *cell = [tableView dequeueReusableCellWithIdentifier:kCellID];
    if (cell == nil) {
        cell = [[UITableViewCell alloc] initWithStyle:UITableViewCellStyleDefault reuseIdentifier:kCellID];
        cell.textLabel.numberOfLines = 0;
    }
    NSUInteger row = (NSUInteger)indexPath.row;
    cell.textLabel.text = self.item.optionTitles[row];
    NSInteger val = [self.item.optionValues[row] integerValue];
    cell.accessoryType = (val == self.selectedValue)
        ? UITableViewCellAccessoryCheckmark : UITableViewCellAccessoryNone;
    return cell;
}

- (void)tableView:(UITableView *)tableView didSelectRowAtIndexPath:(NSIndexPath *)indexPath
{
    [tableView deselectRowAtIndexPath:indexPath animated:YES];
    NSUInteger row = (NSUInteger)indexPath.row;
    if (row >= self.item.optionValues.count) {
        return;
    }
    NSInteger val = [self.item.optionValues[row] integerValue];
    self.selectedValue = val;
    rw_eb_write_single_pref(self.item.key, @(val));
    if (self.onChange != nil) {
        self.onChange(val);
    }
    [tableView reloadData];
    if (self.navigationController != nil) {
        [self.navigationController popViewControllerAnimated:YES];
    } else {
        [self dismissViewControllerAnimated:YES completion:nil];
    }
}

@end

/* ============================================================================
 * Main EdgeBack Settings View Controller (Pure Public UIKit + <PSController>)
 * ==========================================================================*/
@interface RWEdgeBackSettingsViewController () {
    __weak id _psRootController;
    __weak id _psParentController;
    id _psSpecifier;
}
@property (nonatomic, copy) NSArray<RWEdgeBackSettingSection *> *sections;
@property (nonatomic, strong) NSDictionary *cachedFilePrefs;
@end

@implementation RWEdgeBackSettingsViewController

- (instancetype)init
{
    self = [super initWithStyle:UITableViewStyleInsetGrouped];
    if (self) {
        _sections = rw_eb_build_schema();
        self.title = @"侧滑返回";
    }
    return self;
}

- (void)viewDidLoad
{
    [super viewDidLoad];
    self.title = @"侧滑返回";
    self.navigationItem.largeTitleDisplayMode = UINavigationItemLargeTitleDisplayModeNever;
    self.tableView.estimatedRowHeight = 48.0;
    self.tableView.rowHeight = UITableViewAutomaticDimension;
    self.cachedFilePrefs = rw_eb_begin_pref_read();
    [self rw_updateModalCloseButtonIfNeeded];
}

- (void)viewWillAppear:(BOOL)animated
{
    [super viewWillAppear:animated];
    self.cachedFilePrefs = rw_eb_begin_pref_read();
    [self rw_updateModalCloseButtonIfNeeded];
    [self.tableView reloadData];
}

- (void)rw_updateModalCloseButtonIfNeeded
{
    if (self.presentingViewController != nil &&
        (self.navigationController == nil || self.navigationController.viewControllers.firstObject == self) &&
        self.navigationItem.rightBarButtonItem == nil) {
        self.navigationItem.rightBarButtonItem = [[UIBarButtonItem alloc]
            initWithTitle:@"完成"
                    style:UIBarButtonItemStyleDone
                   target:self
                   action:@selector(rw_onDoneTapped:)];
    }
}

- (void)rw_onDoneTapped:(id)sender
{
    (void)sender;
    [self dismissViewControllerAnimated:YES completion:nil];
}

/* --- PSController runtime-compatibility methods (zero PrivateFrameworks static link) --- */
- (void)setRootController:(id)rootController { _psRootController = rootController; }
- (id)rootController { return _psRootController; }
- (void)setParentController:(id)parentController { _psParentController = parentController; }
- (id)parentController { return _psParentController; }
- (void)setSpecifier:(id)specifier { _psSpecifier = specifier; }
- (id)specifier { return _psSpecifier; }
- (id)readPreferenceValue:(id)specifier { (void)specifier; return nil; }
- (void)setPreferenceValue:(id)value specifier:(id)specifier { (void)value; (void)specifier; }
- (BOOL)canBeShownFromSuspendedState { return YES; }

- (void)handleURL:(id)url withCompletion:(id)completion
{
    (void)url;
    if (completion != nil) {
        ((void (^)(void))completion)();
    }
}

- (void)showController:(id)controller
{
    [self showController:controller animate:YES];
}

- (void)showController:(id)controller animate:(BOOL)animate
{
    if (![controller isKindOfClass:[UIViewController class]]) {
        return;
    }
    UIViewController *targetVC = (UIViewController *)controller;
    if (self.navigationController != nil) {
        [self.navigationController pushViewController:targetVC animated:animate];
    } else if (_psParentController != nil &&
               [_psParentController respondsToSelector:@selector(showController:animate:)]) {
        ((void (*)(id, SEL, id, BOOL))objc_msgSend)(
            _psParentController, @selector(showController:animate:), targetVC, animate);
    }
}

/* --- UITableViewDataSource / UITableViewDelegate --- */
- (NSInteger)numberOfSectionsInTableView:(UITableView *)tableView
{
    (void)tableView;
    return (NSInteger)self.sections.count;
}

- (NSInteger)tableView:(UITableView *)tableView numberOfRowsInSection:(NSInteger)section
{
    (void)tableView;
    if (section < 0 || (NSUInteger)section >= self.sections.count) {
        return 0;
    }
    return (NSInteger)self.sections[(NSUInteger)section].items.count;
}

- (NSString *)tableView:(UITableView *)tableView titleForHeaderInSection:(NSInteger)section
{
    (void)tableView;
    if (section < 0 || (NSUInteger)section >= self.sections.count) {
        return nil;
    }
    return self.sections[(NSUInteger)section].header;
}

- (NSString *)tableView:(UITableView *)tableView titleForFooterInSection:(NSInteger)section
{
    (void)tableView;
    if (section < 0 || (NSUInteger)section >= self.sections.count) {
        return nil;
    }
    return self.sections[(NSUInteger)section].footer;
}

- (NSString *)rw_shortTitleForChoiceItem:(RWEdgeBackSettingItem *)item
{
    NSInteger cur = rw_eb_read_int_pref(item, self.cachedFilePrefs);
    for (NSUInteger i = 0; i < item.optionValues.count; i++) {
        if ([item.optionValues[i] integerValue] == cur) {
            if (i < item.optionShortTitles.count) {
                return item.optionShortTitles[i];
            }
            if (i < item.optionTitles.count) {
                return item.optionTitles[i];
            }
        }
    }
    return item.optionShortTitles.firstObject ?: @"";
}

- (UITableViewCell *)tableView:(UITableView *)tableView cellForRowAtIndexPath:(NSIndexPath *)indexPath
{
    RWEdgeBackSettingSection *sec = self.sections[(NSUInteger)indexPath.section];
    RWEdgeBackSettingItem *item = sec.items[(NSUInteger)indexPath.row];

    if (item.kind == RWEdgeBackRowKindSwitch) {
        static NSString *const kSwitchCellID = @"RWEdgeBackSwitchCell";
        UITableViewCell *cell = [tableView dequeueReusableCellWithIdentifier:kSwitchCellID];
        if (cell == nil) {
            cell = [[UITableViewCell alloc] initWithStyle:UITableViewCellStyleDefault reuseIdentifier:kSwitchCellID];
            cell.selectionStyle = UITableViewCellSelectionStyleNone;
            cell.textLabel.numberOfLines = 0;
        }
        cell.textLabel.text = item.title;
        UISwitch *sw = [cell.accessoryView isKindOfClass:[UISwitch class]]
            ? (UISwitch *)cell.accessoryView : [[UISwitch alloc] init];
        [sw removeTarget:nil action:NULL forControlEvents:UIControlEventAllEvents];
        sw.on = rw_eb_read_bool_pref(item, self.cachedFilePrefs);
        objc_setAssociatedObject(sw, kRWEBSwitchKeyAssoc, item.key, OBJC_ASSOCIATION_COPY_NONATOMIC);
        [sw addTarget:self action:@selector(rw_onSwitchChanged:) forControlEvents:UIControlEventValueChanged];
        cell.accessoryView = sw;
        cell.accessoryType = UITableViewCellAccessoryNone;
        return cell;
    }

    if (item.kind == RWEdgeBackRowKindChoice) {
        static NSString *const kChoiceCellID = @"RWEdgeBackChoiceCell";
        UITableViewCell *cell = [tableView dequeueReusableCellWithIdentifier:kChoiceCellID];
        if (cell == nil) {
            cell = [[UITableViewCell alloc] initWithStyle:UITableViewCellStyleValue1 reuseIdentifier:kChoiceCellID];
            cell.textLabel.numberOfLines = 0;
            cell.detailTextLabel.textColor = [UIColor secondaryLabelColor];
        }
        cell.textLabel.text = item.title;
        cell.detailTextLabel.text = [self rw_shortTitleForChoiceItem:item];
        cell.accessoryType = UITableViewCellAccessoryDisclosureIndicator;
        return cell;
    }

    static NSString *const kActionCellID = @"RWEdgeBackActionCell";
    UITableViewCell *cell = [tableView dequeueReusableCellWithIdentifier:kActionCellID];
    if (cell == nil) {
        cell = [[UITableViewCell alloc] initWithStyle:UITableViewCellStyleDefault reuseIdentifier:kActionCellID];
        cell.textLabel.numberOfLines = 0;
    }
    cell.textLabel.text = item.title;
    cell.accessoryType = UITableViewCellAccessoryNone;
    if (item.kind == RWEdgeBackRowKindTestAction) {
        cell.textLabel.textColor = [UIColor systemBlueColor];
        cell.imageView.image = [UIImage systemImageNamed:@"arrow.turn.up.left.circle"];
        cell.imageView.tintColor = [UIColor systemBlueColor];
    } else {
        cell.textLabel.textColor = [UIColor systemRedColor];
        cell.imageView.image = [UIImage systemImageNamed:@"arrow.counterclockwise"];
        cell.imageView.tintColor = [UIColor systemRedColor];
    }
    return cell;
}

- (void)rw_onSwitchChanged:(UISwitch *)sw
{
    NSString *key = objc_getAssociatedObject(sw, kRWEBSwitchKeyAssoc);
    if (key.length == 0) {
        return;
    }
    rw_eb_write_single_pref(key, @(sw.isOn));
    self.cachedFilePrefs = rw_eb_begin_pref_read();
}

- (void)rw_presentChoiceItem:(RWEdgeBackSettingItem *)item fromCell:(UITableViewCell *)cell
{
    NSInteger currentVal = rw_eb_read_int_pref(item, self.cachedFilePrefs);
    __weak typeof(self) weakSelf = self;

    if (self.navigationController != nil) {
        RWEdgeBackOptionListViewController *picker = [[RWEdgeBackOptionListViewController alloc]
            initWithItem:item
           selectedValue:currentVal
                onChange:^(NSInteger newValue) {
                    (void)newValue;
                    __strong typeof(self) strongSelf = weakSelf;
                    if (strongSelf != nil) {
                        strongSelf.cachedFilePrefs = rw_eb_begin_pref_read();
                        [strongSelf.tableView reloadData];
                    }
                }];
        [self.navigationController pushViewController:picker animated:YES];
        return;
    }

    UIAlertController *sheet = [UIAlertController alertControllerWithTitle:item.title
                                                                   message:nil
                                                            preferredStyle:UIAlertControllerStyleActionSheet];
    for (NSUInteger i = 0; i < item.optionTitles.count && i < item.optionValues.count; i++) {
        NSInteger optVal = [item.optionValues[i] integerValue];
        NSString *optTitle = (optVal == currentVal)
            ? [NSString stringWithFormat:@"✓ %@", item.optionTitles[i]]
            : item.optionTitles[i];
        UIAlertAction *act = [UIAlertAction
            actionWithTitle:optTitle
                      style:UIAlertActionStyleDefault
                    handler:^(UIAlertAction *action) {
                        (void)action;
                        rw_eb_write_single_pref(item.key, @(optVal));
                        __strong typeof(self) strongSelf = weakSelf;
                        if (strongSelf != nil) {
                            strongSelf.cachedFilePrefs = rw_eb_begin_pref_read();
                            [strongSelf.tableView reloadData];
                        }
                    }];
        [sheet addAction:act];
    }
    [sheet addAction:[UIAlertAction actionWithTitle:@"取消" style:UIAlertActionStyleCancel handler:nil]];
    if (sheet.popoverPresentationController != nil && cell != nil) {
        sheet.popoverPresentationController.sourceView = cell;
        sheet.popoverPresentationController.sourceRect = cell.bounds;
    }
    [self presentViewController:sheet animated:YES completion:nil];
}

- (void)rw_triggerTestEdgeBack
{
    notify_post(kRWEBReloadNotify);
    notify_post(kRWEBTestBackNotify);

    UIImpactFeedbackGenerator *gen = [[UIImpactFeedbackGenerator alloc]
        initWithStyle:UIImpactFeedbackStyleLight];
    [gen impactOccurred];
}

- (void)rw_confirmResetDefaultsFromCell:(UITableViewCell *)cell
{
    __weak typeof(self) weakSelf = self;
    UIAlertController *alert = [UIAlertController
        alertControllerWithTitle:@"恢复默认设置"
                         message:@"确定将全部 11 项侧滑返回设置恢复为默认推荐值吗？"
                  preferredStyle:UIAlertControllerStyleActionSheet];
    [alert addAction:[UIAlertAction actionWithTitle:@"恢复默认"
                                              style:UIAlertActionStyleDestructive
                                            handler:^(UIAlertAction *action) {
        (void)action;
        __strong typeof(self) strongSelf = weakSelf;
        if (strongSelf == nil) {
            return;
        }
        NSMutableDictionary *defaults = [NSMutableDictionary dictionary];
        for (RWEdgeBackSettingSection *sec in strongSelf.sections) {
            for (RWEdgeBackSettingItem *it in sec.items) {
                if (it.kind == RWEdgeBackRowKindSwitch && it.key.length > 0) {
                    defaults[it.key] = @(it.defaultBool);
                } else if (it.kind == RWEdgeBackRowKindChoice && it.key.length > 0) {
                    defaults[it.key] = @(it.defaultInt);
                }
            }
        }
        rw_eb_write_prefs_dict(defaults);
        strongSelf.cachedFilePrefs = rw_eb_begin_pref_read();
        [strongSelf.tableView reloadData];
    }]];
    [alert addAction:[UIAlertAction actionWithTitle:@"取消"
                                              style:UIAlertActionStyleCancel
                                            handler:nil]];
    if (alert.popoverPresentationController != nil && cell != nil) {
        alert.popoverPresentationController.sourceView = cell;
        alert.popoverPresentationController.sourceRect = cell.bounds;
    }
    [self presentViewController:alert animated:YES completion:nil];
}

- (void)tableView:(UITableView *)tableView didSelectRowAtIndexPath:(NSIndexPath *)indexPath
{
    [tableView deselectRowAtIndexPath:indexPath animated:YES];
    RWEdgeBackSettingSection *sec = self.sections[(NSUInteger)indexPath.section];
    RWEdgeBackSettingItem *item = sec.items[(NSUInteger)indexPath.row];
    UITableViewCell *cell = [tableView cellForRowAtIndexPath:indexPath];

    switch (item.kind) {
        case RWEdgeBackRowKindSwitch:
            break;
        case RWEdgeBackRowKindChoice:
            [self rw_presentChoiceItem:item fromCell:cell];
            break;
        case RWEdgeBackRowKindTestAction:
            [self rw_triggerTestEdgeBack];
            break;
        case RWEdgeBackRowKindResetAction:
            [self rw_confirmResetDefaultsFromCell:cell];
            break;
    }
}

@end

/* ============================================================================
 * Entry 1: Settings -> General (PSListController / PSGGeneralController hook)
 * ==========================================================================*/
static id (*orig_generalSpecifiers)(id, SEL) = NULL;
static id (*orig_listSpecifiers)(id, SEL) = NULL;

static BOOL
rw_eb_specifier_array_has_id(NSArray *arr, NSSet<NSString *> *ids)
{
    SEL idSel = @selector(identifier);
    for (id obj in arr) {
        if (![obj respondsToSelector:idSel]) {
            continue;
        }
        id ident = ((id (*)(id, SEL))objc_msgSend)(obj, idSel);
        if ([ident isKindOfClass:[NSString class]] && [ids containsObject:(NSString *)ident]) {
            return YES;
        }
    }
    return NO;
}

static NSInteger
rw_eb_lookup_ps_link_cell_type(void)
{
    Class tableCellCls = objc_getClass("PSTableCell");
    SEL ctSel = @selector(cellTypeFromString:);
    if (tableCellCls != Nil && [tableCellCls respondsToSelector:ctSel]) {
        NSInteger ct = ((NSInteger (*)(Class, SEL, NSString *))objc_msgSend)(
            tableCellCls, ctSel, @"PSLinkCell");
        if (ct >= 0) {
            return ct;
        }
    }
    return 1; /* PSLinkCell == 1 in Preferences.framework */
}

static id
rw_eb_make_group_specifier(Class specCls)
{
    SEL grpIdSel = @selector(groupSpecifierWithID:name:);
    SEL grpNameSel = @selector(groupSpecifierWithName:);
    id groupSpec = nil;
    if ([specCls respondsToSelector:grpIdSel]) {
        groupSpec = ((id (*)(Class, SEL, NSString *, NSString *))objc_msgSend)(
            specCls, grpIdSel, kRWEBGroupSpecID, @"HakIOS 增强");
    } else if ([specCls respondsToSelector:grpNameSel]) {
        groupSpec = ((id (*)(Class, SEL, NSString *))objc_msgSend)(
            specCls, grpNameSel, @"HakIOS 增强");
        SEL setIdSel = @selector(setIdentifier:);
        if (groupSpec != nil && [groupSpec respondsToSelector:setIdSel]) {
            ((void (*)(id, SEL, NSString *))objc_msgSend)(groupSpec, setIdSel, kRWEBGroupSpecID);
        }
    }
    SEL setPropSel = @selector(setProperty:forKey:);
    if (groupSpec != nil && [groupSpec respondsToSelector:setPropSel]) {
        ((void (*)(id, SEL, id, id))objc_msgSend)(
            groupSpec, setPropSel,
            @"调节安卓风格边缘侧滑返回、流光/胶囊视觉与线性马达震动。",
            @"footerText");
    }
    return groupSpec;
}

static id
rw_eb_make_link_specifier(Class specCls)
{
    SEL prefSel = @selector(preferenceSpecifierNamed:target:set:get:detail:cell:edit:);
    if (![specCls respondsToSelector:prefSel]) {
        return nil;
    }
    NSInteger linkCellType = rw_eb_lookup_ps_link_cell_type();
    id linkSpec = ((id (*)(Class, SEL, NSString *, id, SEL, SEL, Class, NSInteger, Class))objc_msgSend)(
        specCls, prefSel,
        @"侧滑返回",
        nil,
        NULL,
        NULL,
        [RWEdgeBackSettingsViewController class],
        linkCellType,
        Nil);
    if (linkSpec == nil) {
        return nil;
    }
    SEL setIdSel = @selector(setIdentifier:);
    if ([linkSpec respondsToSelector:setIdSel]) {
        ((void (*)(id, SEL, NSString *))objc_msgSend)(linkSpec, setIdSel, kRWEBLinkSpecID);
    }
    SEL setPropSel = @selector(setProperty:forKey:);
    if ([linkSpec respondsToSelector:setPropSel]) {
        UIImage *icon = [UIImage systemImageNamed:@"arrow.turn.up.left.circle"];
        if (icon != nil) {
            ((void (*)(id, SEL, id, id))objc_msgSend)(linkSpec, setPropSel, icon, @"iconImage");
        }
    }
    return linkSpec;
}

static id
rw_eb_augment_general_specifiers(id self, id origResult)
{
    if (![origResult isKindOfClass:[NSArray class]]) {
        return origResult;
    }
    NSArray *arr = (NSArray *)origResult;
    if (arr.count == 0) {
        return origResult;
    }

    static NSSet<NSString *> *sExistingSet = nil;
    static NSSet<NSString *> *sGeneralMarkerSet = nil;
    static dispatch_once_t onceToken;
    dispatch_once(&onceToken, ^{
        sExistingSet = [NSSet setWithObjects:kRWEBLinkSpecID, kRWEBGroupSpecID, nil];
        sGeneralMarkerSet = [NSSet setWithObjects:@"About", @"ABOUT", @"SOFTWARE_UPDATE_LINK", nil];
    });

    if (rw_eb_specifier_array_has_id(arr, sExistingSet)) {
        return origResult;
    }
    if (!rw_eb_specifier_array_has_id(arr, sGeneralMarkerSet)) {
        return origResult;
    }

    Class specCls = objc_getClass("PSSpecifier");
    if (specCls == Nil) {
        return origResult;
    }
    id groupSpec = rw_eb_make_group_specifier(specCls);
    id linkSpec = rw_eb_make_link_specifier(specCls);
    if (groupSpec == nil || linkSpec == nil) {
        return origResult;
    }

    if ([arr isKindOfClass:[NSMutableArray class]]) {
        NSMutableArray *m = (NSMutableArray *)arr;
        [m addObject:groupSpec];
        [m addObject:linkSpec];
        return m;
    }

    NSMutableArray *updated = [arr mutableCopy];
    [updated addObject:groupSpec];
    [updated addObject:linkSpec];

    Class psListCls = objc_getClass("PSListController");
    Ivar specIvar = (psListCls != Nil) ? class_getInstanceVariable(psListCls, "_specifiers") : NULL;
    if (specIvar != NULL) {
        @synchronized(self) {
            object_setIvar(self, specIvar, updated);
        }
        SEL prepSel = @selector(prepareSpecifiersMetadata);
        if ([self respondsToSelector:prepSel]) {
            ((void (*)(id, SEL))objc_msgSend)(self, prepSel);
        }
    } else {
        SEL setSpecsSel = @selector(setSpecifiers:);
        if ([self respondsToSelector:setSpecsSel]) {
            ((void (*)(id, SEL, id))objc_msgSend)(self, setSpecsSel, updated);
        }
    }
    return updated;
}

static id
hook_generalSpecifiers(id self, SEL _cmd)
{
    id res = orig_generalSpecifiers ? orig_generalSpecifiers(self, _cmd) : nil;
    return rw_eb_augment_general_specifiers(self, res);
}

static id
hook_listSpecifiers(id self, SEL _cmd)
{
    id res = orig_listSpecifiers ? orig_listSpecifiers(self, _cmd) : nil;
    return rw_eb_augment_general_specifiers(self, res);
}

void
rw_edgeback_install_preferences_ui(void)
{
    static dispatch_once_t onceToken;
    dispatch_once(&onceToken, ^{
        Protocol *psProto = objc_getProtocol("PSController");
        if (psProto != NULL) {
            class_addProtocol([RWEdgeBackSettingsViewController class], psProto);
        }

        SEL specSel = @selector(specifiers);
        Class listCls = objc_getClass("PSListController");
        Method mList = (listCls != Nil) ? class_getInstanceMethod(listCls, specSel) : NULL;
        if (mList != NULL) {
            orig_listSpecifiers = (id (*)(id, SEL))method_setImplementation(mList, (IMP)hook_listSpecifiers);
        }

        Class genCls = objc_getClass("PSGGeneralController");
        Method mGen = (genCls != Nil) ? class_getInstanceMethod(genCls, specSel) : NULL;
        if (mGen != NULL && mGen != mList) {
            orig_generalSpecifiers = (id (*)(id, SEL))method_setImplementation(mGen, (IMP)hook_generalSpecifiers);
        }
    });
}
