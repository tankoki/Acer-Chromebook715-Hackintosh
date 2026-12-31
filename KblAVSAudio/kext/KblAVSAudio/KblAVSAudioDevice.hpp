#ifndef KblAVSAudioDevice_hpp
#define KblAVSAudioDevice_hpp

#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOCommandGate.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/pwr_mgt/RootDomain.h>

// UserClient method selectors
enum {
    kKblAVS_StartPlayback  = 0,
    kKblAVS_StopPlayback   = 1,
    kKblAVS_GetPosition    = 2,
    kKblAVS_UpdateSPIB     = 3,
    kKblAVS_StartCapture   = 4,
    kKblAVS_StopCapture    = 5,
    kKblAVS_GetCapPosition = 6,
    kKblAVS_StartSpeakerTest = 7,   // controlled speaker first-light
    kKblAVS_MethodCount    = 8
};

// Shared buffer memory types for clientMemoryForType
enum {
    kKblAVS_MemPlayback = 0,
    kKblAVS_MemCapture  = 1,
    // A single 4 KiB page of coordination flags shared with the plugin.
    // Byte 0: clamshell-muted. When non-zero, the plugin bzero's its own
    // just-written output region in DoIOOperation(WriteMix) so the audio
    // stream is digitally silenced at the source — without touching HDA
    // DMA or the DSP (avoids the PCM_PARAMS/FAILED-core-power breakage
    // that a hardware-level pause caused).
    kKblAVS_MemFlags    = 2
};

// Byte offsets within the kKblAVS_MemFlags page.
#define kKblAVS_FlagOff_ClamshellMuted  0

#define kKblAVS_BufferFrames    16384
#define kKblAVS_BytesPerFrame   4       // S16 stereo (playback)
#define kKblAVS_BufferSize      (kKblAVS_BufferFrames * kKblAVS_BytesPerFrame)
// DMIC capture: 2ch S32 @ 48kHz (Mint avsdmic/pcm2c hw_params — gold standard;
// ChromeOS is 4ch but that's a different firmware, not ours).
#define kKblAVS_CapChannels     2
#define kKblAVS_CapBytesPerFrame (kKblAVS_CapChannels * 4)  // 16
#define kKblAVS_CapBufferSize   (kKblAVS_BufferFrames * kKblAVS_CapBytesPerFrame)

class KblAVSAudioUserClient;

class KblAVSAudioDevice : public IOService {
    OSDeclareDefaultStructors(KblAVSAudioDevice)
    friend class KblAVSAudioUserClient;

public:
    bool init(OSDictionary *dict = nullptr) override;
    void free() override;
    IOService *probe(IOService *provider, SInt32 *score) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;

    IOReturn setPowerState(unsigned long powerStateOrdinal, IOService *whatDevice) override;

    // Playback (called by UserClient — serialized via commandGate)
    IOReturn startPlayback();
    IOReturn stopPlayback();
    UInt32   getSamplePosition();
    IOReturn updateSPIB(UInt32 byteOffset);
    IOBufferMemoryDescriptor *getSharedBuffer() { return sharedDmaBuf; }

    // Capture (called by UserClient — serialized via commandGate)
    IOReturn startCapture();
    IOReturn startSpeakerTest();   // controlled speaker first-light
    IOReturn stopCapture();
    UInt32   getCapturePosition();
    IOBufferMemoryDescriptor *getCaptureBuffer() { return capDmaBuf; }

private:
    IOPCIDevice *pciDevice;
    IOMemoryMap *hdaBarMap;
    IOMemoryMap *dspBarMap;

    // Saved from start() for UserClient use
    volatile UInt8 *hdaBase;
    volatile UInt8 *dspBase;
    UInt32 ppCap, spibCap, mlCap;
    int sIdx;                  // playback stream index
    UInt32 sTag, sd;           // playback stream tag & SD offset
    int capIdx;                // capture stream index
    UInt32 capTag, capSd;      // capture stream tag & SD offset
    UInt32 outboxOff;
    bool hwReady;
    bool isPlaying;
    bool isCapturing;
    bool lastJackState;         // true = headphone inserted
    IOTimerEventSource *jackTimer;
    void jackPoll(IOTimerEventSource *sender);
    bool jackInserted();   // fresh read of DA7219 AAD STATUS_A bit0 (jack present)

    // Serialization: all hw-touching paths (setPowerState, UserClient methods,
    // WillSleep message, jackPoll) run on the same workloop via commandGate.
    // Eliminates races between PM callbacks and user path — the root cause
    // of clamshell-sleep deadlocks.
    IOCommandGate     *commandGate;
    IOPMrootDomain    *rootDomain;
    // Notifier from registerInterest(gIOGeneralInterest, ...). THIS is how
    // we receive system-level messages like kIOMessageSystemWillSleep and
    // kIOPMMessageClamshellStateChange. registerInterestedDriver (PM-state
    // interest) does NOT receive them — that was the earlier bug.
    IONotifier        *powerNotifier;

    static IOReturn    sPowerInterestHandler(void *target, void *refCon,
                                             UInt32 messageType, IOService *provider,
                                             void *messageArg, vm_size_t argSize);

    // Gated implementations. Callers must already hold workloop (either via
    // commandGate->runAction, or by running inside a workloop event source
    // callback such as jackPoll).
    IOReturn setPowerStateGated(unsigned long powerStateOrdinal);
    IOReturn startPlaybackGated();
    IOReturn runPlaybackPipeline(UInt8 fePpl, UInt8 bePpl, const char *playProp);
    IOReturn stopPlaybackGated();
    IOReturn startCaptureGated();
    IOReturn stopCaptureGated();
    void     handleWillSleepGated();
    // Clamshell state change — fires on short clamshell close where the
    // system never reaches kIOMessageSystemWillSleep. Pauses HDA DMA so the
    // ring buffer can't loop audibly, and resumes it on open.
    void     handleClamshellChangeGated(bool closed);

    // Fast mute: DMA buffer bzero (codec-agnostic digital silence). Called on the
    // kIOMessageSystemWillSleep early notification and at shutdownDSP entry,
    // so the PM sleep window cannot produce "last-frame looping" audio.
    void     fastMute();

    // IOCommandGate::Action static wrappers.
    static IOReturn s_setPowerState(OSObject *o, void *a0, void *, void *, void *);
    static IOReturn s_startPlayback(OSObject *o, void *, void *, void *, void *);
    static IOReturn s_stopPlayback (OSObject *o, void *, void *, void *, void *);
    static IOReturn s_startCapture (OSObject *o, void *, void *, void *, void *);
    static IOReturn s_startSpeakerTest(OSObject *o, void *, void *, void *, void *);
    static IOReturn s_stopCapture  (OSObject *o, void *, void *, void *, void *);
    static IOReturn s_handleWillSleep(OSObject *o, void *, void *, void *, void *);
    static IOReturn s_handleClamshellChange(OSObject *o, void *closed, void *, void *, void *);

    // Hardware init (called from start() and setPowerState on wake)
    bool initDSP();

    // ===== IPC4 path build (headset DA7219 / SSP1 DSP path only) =====
    // Generic IPC4 send primitive (polling), promoted from the initDSP
    // lambda so startPlayback can reuse it. See KblAVSAudioDevice.cpp.
    //   primary -> HIPCI(0x48)|BUSY ; ext written first to HIPCIE(0x4C).
    //   tx written to downlink(0xA000) before doorbell; LARGE_CONFIG_GET reply
    //   payload read from uplink(0x9000). Returns reply status (0=OK,
    //   0xFFFFFFFF=timeout). Must be called on the workloop (single in-flight).
    IOReturn sendIpc4(UInt32 primary, UInt32 ext,
                      const void *tx, UInt32 txSize,
                      void *rx, UInt32 *rxSize);

    // MODULES_INFO module-id table (parsed from the LARGE_CONFIG_GET(9)).
    // Populated by parseModulesInfo(); -1 = not found.
    UInt32 copierModId;   // AVS_COPIER_MOD_UUID  -> module_id
    UInt32 peakvolModId;  // AVS_PEAKVOL_MOD_UUID -> module_id (for the speaker)
    bool   modIdsValid;
    // Parse a MODULES_INFO reply blob (avs_mods_info: u32 count + entries[116]).
    void parseModulesInfo(const void *reply, UInt32 size);

    // Build + tear down the headset (DA7219/SSP1) DSP pipeline. Headset only:
    // host-copier(FE) -> SSP1-copier(BE), per the Atlas da7219 topology (NO
    // peakvol in the HP path). Returns kIOReturnSuccess on full build.
    IOReturn buildHeadphonePath();
    void     teardownHeadphonePath();
    bool     hpPathBuilt;   // pipeline instances currently live
    UInt8    fePplId, bePplId;     // allocated pipeline ids
    UInt8    hostCopierInst, ssp1CopierInst;  // module instance ids
    // IPC4 SET_PIPELINE_STATE + generic HDA host-stream DMA start/stop.
    IOReturn setPplState(UInt8 pplId, UInt16 state);
    void     prepareHostStreamDMA();   // decouple + reset + BDL/CBL/LVI/FMT(quirk), no RUN
    void     runHostStreamDMA();       // SD_CTL.RUN (after path PAUSED)
    void     stopHostStreamDMA();
    // ===== DMIC capture (internal Digital Microphone, 2ch/S32/48k) =====
    // DSP path: DMIC-copier(BE, NHLT blob) -> internal-copier -> peakvol -> host-copier(FE).
    // Mirrors the playback path; no I2C codec (PDM mic driven by DSP + NHLT).
    IOReturn buildDmicPath();
    void     teardownDmicPath();
    void     prepareCaptureStreamDMA();  // input HDA stream: decouple+reset+BDL+FMT(0x0041)
    void     runCaptureStreamDMA();      // SD_CTL.RUN
    void     stopCaptureStreamDMA();
    bool     dmicPathBuilt;
    UInt8    capFePplId, capBePplId;          // capture pipeline ids
    UInt8    capDmicInst, capInternalInst, capHostInst, capPeakvolInst;  // module instance ids
    // Full DSP/HDA teardown. Polls DSP_ADSPCS (50 ms) and HDA GCTL
    // reset (100 ms) — safe when caller knows hardware is live. Used by
    // startPlayback/startCapture error-recovery paths.
    void shutdownDSPGated();
    // Sleep-path teardown. NO MMIO polls, NO HDA reset, NO IPC. Only codec
    // mute + state reset. Avoids the kernel deadlock observed on long
    // clamshell close: macOS PM can start gating PCI power before
    // setPowerState(0) returns, turning any rd32(hdaBase,...) into an
    // infinite hang on the PCI bus with no panic log. Wake's initDSP()
    // rebuilds everything anyway, so the sleep-side teardown is pointless
    // work — delegate it to the PCI D3 auto-power transition.
    void shutdownForSleepGated();

    // I2C (DesignWare LPSS I2C3 on nami/CB715)
    IOPCIDevice *i2cPciDevice;
    IOMemoryMap *i2cBarMap;
    volatile UInt8 *i2cBase;
    // MAX98357A SDMODE GPIO (SPT-LP GPP_A23 @ 0xFDAF04B8, active high)
    IOMemoryDescriptor *gpioDesc;
    IOMemoryMap *gpioMap;
    volatile UInt8 *gpioBase;
    bool initMax98357Gpio();
    bool initI2C();
    // DA7219 headset codec (8-bit/8-bit I2C).
    bool   da7219Write(UInt8 reg, UInt8 val);
    UInt8  da7219Read(UInt8 reg);
    bool   da7219Update(UInt8 reg, UInt8 mask, UInt8 val);
    bool   initDA7219();         // boot: I2C + CHIP_ID + static config (no PLL/power)
    // MAX98373 speaker amps (16-bit reg / 8-bit data, I2C 0x31/0x32 on I2C4).
    UInt8  curI2cTar;            // tracks DesignWare DW_IC_TAR (0x1A DA7219 / 0x31 / 0x32)
    void   i2cSetTar(UInt8 addr);
    bool   max98373Write(UInt8 amp, UInt16 reg, UInt8 val);
    UInt8  max98373Read(UInt8 amp, UInt16 reg);
    bool   max98373Update(UInt8 amp, UInt16 reg, UInt8 mask, UInt8 val);
    bool   probeMAX98373();      // read REV_ID (SAFE, no amp power)
    bool   initMAX98373Static(); // static config + protection armed (amp OFF)
    bool   max98373ArmCheck(UInt8 amp);  // read-back gate: BDE/DHT/Limiter armed?
    // DSP SSP0 speaker path + controlled enable.
    IOReturn buildSpeakerPath();         // host-copier->peakvol->bridge->SSP0-copier
    void     teardownSpeakerPath();
    bool     speakerOn();                // read-back gate -> low V/vol -> SPK_EN -> GLOBAL_EN -> fault check
    void     speakerOff();               // GLOBAL_EN off -> SPK_EN off (protections stay armed)
    IOReturn startSpeakerTestGated();    // controlled first-light: build path + run DMA + speakerOn
    bool     spkPathBuilt;
    UInt8    spkFePplId, spkBePplId;
    UInt8    spkHostInst, spkPeakvolInst, spkBridgeInst, spkSspInst;
    bool   da7219PlaybackOn();   // playback: PLL/SRM + power-up + unmute (needs SSP1 MCLK)
    void   da7219PlaybackOff();  // stop: mute + power-down + stop PLL

    // Playback shared DMA buffer
    IOBufferMemoryDescriptor *sharedDmaBuf;
    IOBufferMemoryDescriptor *sharedBdlBuf;

    // Capture shared DMA buffer
    IOBufferMemoryDescriptor *capDmaBuf;
    IOBufferMemoryDescriptor *capBdlBuf;

    // Coordination flag page shared with the plugin (see kKblAVS_MemFlags).
    // The plugin maps this read-only-ish page via IOConnectMapMemory64 and
    // checks flagsBuf[kKblAVS_FlagOff_ClamshellMuted] on every IO cycle.
    IOBufferMemoryDescriptor *flagsBuf;
public:
    IOBufferMemoryDescriptor *getFlagsBuffer() { return flagsBuf; }
};

class KblAVSAudioUserClient : public IOUserClient {
    OSDeclareDefaultStructors(KblAVSAudioUserClient)
public:
    bool initWithTask(task_t owningTask, void *securityToken, UInt32 type) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    IOReturn clientClose() override;
    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options,
                                 IOMemoryDescriptor **memory) override;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *arguments,
                           IOExternalMethodDispatch *dispatch, OSObject *target,
                           void *reference) override;
private:
    KblAVSAudioDevice *device;
    task_t clientTask;
    static IOReturn sStart(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a);
    static IOReturn sStop(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a);
    static IOReturn sGetPos(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a);
    static IOReturn sUpdateSPIB(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a);
    static IOReturn sStartCap(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a);
    static IOReturn sStartSpkTest(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a);
    static IOReturn sStopCap(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a);
    static IOReturn sGetCapPos(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a);
    static const IOExternalMethodDispatch sMethods[kKblAVS_MethodCount];
};

#endif
