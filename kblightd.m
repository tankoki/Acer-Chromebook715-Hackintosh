#import <Cocoa/Cocoa.h>
#import <Carbon/Carbon.h>
#import <IOKit/IOKitLib.h>
#import <stdio.h>
#import <stdlib.h>

#define KEY_MINUS  27  // '-'
#define KEY_EQUAL  24  // '=' / '+'
#define KEY_COMMA  43  // ','
#define KEY_PERIOD 47  // '.'
#define STEP_COUNT 6

static const uint64_t kLevels[STEP_COUNT] = { 0, 512, 1200, 2048, 3072, 4095 };
static int gLevelIdx = 0;

static void setKeyboardBrightness(uint64_t val) {
    io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("AppleLMUController"));
    if (!svc) return;
    io_connect_t conn = 0;
    if (IOServiceOpen(svc, mach_task_self(), 0, &conn) == KERN_SUCCESS) {
        uint64_t in[2] = { 0, val };
        uint64_t out[2] = { 0, 0 };
        uint32_t outCnt = 1;
        IOConnectCallMethod(conn, 2, in, 2, NULL, 0, out, &outCnt, NULL, NULL);
        IOServiceClose(conn);
    }
    IOObjectRelease(svc);
}

static OSStatus hotKeyHandler(EventHandlerCallRef nextHandler, EventRef theEvent, void *userData) {
    (void)nextHandler;
    (void)userData;
    EventHotKeyID hkID;
    if (GetEventParameter(theEvent, kEventParamDirectObject, typeEventHotKeyID, NULL, sizeof(hkID), NULL, &hkID) == noErr) {
        if (hkID.id == 1 || hkID.id == 3) {
            if (gLevelIdx > 0) gLevelIdx--;
            setKeyboardBrightness(kLevels[gLevelIdx]);
        } else if (hkID.id == 2 || hkID.id == 4) {
            if (gLevelIdx < STEP_COUNT - 1) gLevelIdx++;
            setKeyboardBrightness(kLevels[gLevelIdx]);
        }
    }
    return noErr;
}

int main(void) {
    @autoreleasepool {
        [NSApplication sharedApplication];
        [NSApp setActivationPolicy:NSApplicationActivationPolicyProhibited];

        // Default to off on login
        setKeyboardBrightness(kLevels[gLevelIdx]);

        EventTypeSpec eventType;
        eventType.eventClass = kEventClassKeyboard;
        eventType.eventKind = kEventHotKeyPressed;
        InstallApplicationEventHandler(&hotKeyHandler, 1, &eventType, NULL, NULL);

        EventHotKeyRef ref1, ref2, ref3, ref4;
        EventHotKeyID id1 = { 'KBLT', 1 }; // Control + '-'
        EventHotKeyID id2 = { 'KBLT', 2 }; // Control + '=' ('+')
        EventHotKeyID id3 = { 'KBLT', 3 }; // Control + Option + ','
        EventHotKeyID id4 = { 'KBLT', 4 }; // Control + Option + '.'

        RegisterEventHotKey(KEY_MINUS,  controlKey,             id1, GetApplicationEventTarget(), 0, &ref1);
        RegisterEventHotKey(KEY_EQUAL,  controlKey,             id2, GetApplicationEventTarget(), 0, &ref2);
        RegisterEventHotKey(KEY_COMMA,  controlKey | optionKey, id3, GetApplicationEventTarget(), 0, &ref3);
        RegisterEventHotKey(KEY_PERIOD, controlKey | optionKey, id4, GetApplicationEventTarget(), 0, &ref4);

        [NSApp run];
    }
    return 0;
}
