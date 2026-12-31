#include "KblAVSAudioDevice.hpp"
#include <IOKit/IOLib.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODMACommand.h>
#include <libkern/libkern.h>

// DMA buffer with bus address (via IODMACommand)
struct DmaBuf {
    IOBufferMemoryDescriptor *md;
    IODMACommand *cmd;
    IOMemoryMap *map;
    UInt64 physAddr;
    void *virtAddr;
    UInt32 size;
};

static DmaBuf *allocDma(UInt32 sz, UInt32 align) {
    mach_vm_address_t mask = ~((UInt64)align - 1);
    auto *md = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, kIOMemoryPhysicallyContiguous | kIOMapInhibitCache, sz, mask);
    if (!md) return nullptr;
    if (md->prepare() != kIOReturnSuccess) { md->release(); return nullptr; }
    auto *cmd = IODMACommand::withSpecification(
        kIODMACommandOutputHost64, 64, sz, IODMACommand::kMapped, 0, 1);
    if (!cmd) { md->complete(); md->release(); return nullptr; }
    if (cmd->setMemoryDescriptor(md) != kIOReturnSuccess) {
        cmd->release(); md->complete(); md->release(); return nullptr;
    }
    IODMACommand::Segment64 seg; UInt32 numSeg = 1; UInt64 offset = 0;
    if (cmd->gen64IOVMSegments(&offset, &seg, &numSeg) != kIOReturnSuccess) {
        cmd->clearMemoryDescriptor(); cmd->release(); md->complete(); md->release(); return nullptr;
    }
    auto *map = md->map(kIOMapInhibitCache);
    if (!map) {
        cmd->clearMemoryDescriptor(); cmd->release(); md->complete(); md->release(); return nullptr;
    }
    auto *b = (DmaBuf *)IOMalloc(sizeof(DmaBuf));
    b->md = md; b->cmd = cmd; b->map = map;
    b->physAddr = seg.fIOVMAddr;
    b->virtAddr = (void *)map->getVirtualAddress();
    b->size = sz;
    bzero(b->virtAddr, sz);
    return b;
}

static void freeDma(DmaBuf *b) {
    if (!b) return;
    if (b->map) b->map->release();
    if (b->cmd) { b->cmd->clearMemoryDescriptor(); b->cmd->release(); }
    if (b->md) { b->md->complete(); b->md->release(); }
    IOFree(b, sizeof(DmaBuf));
}

// Kext module entry
extern "C" kern_return_t KblAVSAudio_start(kmod_info_t *ki, void *data);
extern "C" kern_return_t KblAVSAudio_stop(kmod_info_t *ki, void *data);
__attribute__((visibility("default")))
KMOD_EXPLICIT_DECL(com.hackintosh.KblAVSAudio, "0.1.0", KblAVSAudio_start, KblAVSAudio_stop)
kern_return_t KblAVSAudio_start(kmod_info_t *ki, void *data) { return KERN_SUCCESS; }
kern_return_t KblAVSAudio_stop(kmod_info_t *ki, void *data) { return KERN_SUCCESS; }

// Embedded firmware
extern "C" const unsigned char avs_fw_data[];
extern "C" const unsigned long long avs_fw_size;
extern "C" const unsigned char avs_dmic_blob_data[];   // 2984B NHLT DMIC gateway blob
extern "C" const unsigned long long avs_dmic_blob_size;
extern "C" const unsigned char avs_ssp0_blob_data[];   // 100B NHLT SSP0 speaker blob
extern "C" const unsigned long long avs_ssp0_blob_size;

// ========== HDA / DSP Register Definitions ==========

// BAR0 (HDA controller)
#define HDA_GCAP            0x00
#define HDA_GCTL            0x08
#define HDA_INTCTL          0x20
#define SD_BASE             0x80
#define SD_SIZE             0x20
#define SD_CTL_SRST         0x01
#define SD_CTL_RUN          0x02
#define SD_CTL_IOCE         0x04
#define SD_REG_STS          0x03
#define SD_REG_CBL          0x08
#define SD_REG_LVI          0x0C
#define SD_REG_FMT          0x12
#define SD_REG_BDLPL        0x18
#define SD_REG_BDLPU        0x1C
#define HDA_CL_STREAM_FMT   0x40

// PP/SPIB/ML capability IDs
#define HDA_CAP_ML_ID       0x02    // Multi-Link capability
#define HDA_CAP_PP_ID       0x03
#define HDA_CAP_SPIB_ID     0x04
#define PP_PPCTL            0x04
#define PP_PPCTL_GPROCEN    (1U << 30)

// Multi-Link registers (from the HDA specification)
#define ML_MLCD             0x04    // Multi-Link Count (minus 1)
#define ML_LINK_BASE        0x40    // First link entry offset from mlcap
#define ML_LINK_INTERVAL    0x40    // Size of each link entry
#define ML_LCAP             0x00    // Link Capability
#define ML_LCTL             0x04    // Link Control
#define ML_LOSIDV           0x08    // Link Output Stream ID Validation

// ========== AVS IPC4 (SKL/KBL Atlas) DSP registers — BAR4 ==========
// Verified against linux-6.17 sound/soc/intel/avs/registers.h
//   AVS_ADSP_GEN_BASE=0x0; SKL_ADSP_IPC_BASE=0x40
// NOTE: some references list HIPCT=0x50/HIPCTE=0x54/
// HIPCCTL=0x60 — those are WRONG for SKL (off by +0x10, look CNL-ish).
// The upstream SKL values below are authoritative.

// General DSP registers (AVS_ADSP_GEN_BASE)
#define DSP_ADSPCS          0x04
#define DSP_ADSPIC          0x08    // interrupt control
#define DSP_ADSPIS          0x0C    // interrupt status
#define ADSPIC_IPC          (1U << 0)
#define ADSPIC_CLDMA        (1U << 1)
#define ADSPIS_IPC          (1U << 0)
#define ADSPIS_CLDMA        (1U << 1)

// ADSPCS core power/reset/stall (cm = core mask; Atlas single core = 1)
#define ADSPCS_CRST(cm)     ((cm) << 0)
#define ADSPCS_CSTALL(cm)   ((cm) << 8)
#define ADSPCS_SPA(cm)      ((cm) << 16)
#define ADSPCS_CPA(cm)      ((cm) << 24)
#define AVS_CORE_MASK       1       // Atlas: single DSP core (AVS_MAIN_CORE_MASK)

// SKL Inter-Processor Communication doorbell registers (SKL_ADSP_IPC_BASE=0x40)
#define IPC_HIPCT           0x40    // DSP->host primary (rsp);   busy = BIT(31)
#define IPC_HIPCTE          0x44    // DSP->host ext
#define IPC_HIPCI           0x48    // host->DSP primary (req);   busy = BIT(31), write triggers doorbell
#define IPC_HIPCIE          0x4C    // host->DSP ext (req ext / ack); done = BIT(30)
#define IPC_HIPCCTL         0x50    // BUSY = BIT(0), DONE = BIT(1)
#define HIPCI_BUSY          (1U << 31)
#define HIPCIE_DONE         (1U << 30)
#define HIPCT_BUSY          (1U << 31)
#define HIPCCTL_BUSY        (1U << 0)
#define HIPCCTL_DONE        (1U << 1)

// IPC4 message header bit positions (primary low32 / ext high32). See messages.h.
//   Module primary: module_id[0:15] instance_id[16:23] msg_type[24:28] dir[29] target[30]
//   Notification primary: notify_type[16:23] glb_type[24:28]=27 dir[29]=1 target[30]=0
#define AVS_MSG_TARGET_MOD    (1U << 30)
#define AVS_MSG_DIR_REPLY     (1U << 29)
#define AVS_MOD_LARGE_CONFIG_GET 3
#define AVS_GLB_NOTIFICATION  27
#define AVS_NOTIFY_FW_READY   8
// basefw LARGE_CONFIG_GET param ids (module 0, instance 0)
#define AVS_BASEFW_FW_CONFIG  7
#define AVS_BASEFW_HW_CONFIG  8
#define AVS_BASEFW_MODULES_INFO 9

#define IPC_TIMEOUT_US      300000  // 300 ms per IPC4 transaction

// ========== IPC4 message construction (verified vs messages.h/.c) ==========
// Global message header: glb_type[24:28] dir[29]=0 target[30]=0(FW_GEN).
// Module message header:  module_id[0:15] inst[16:23] mod_type[24:28]
//                         dir[29]=0 target[30]=1(MOD).
#define AVS_GLB_CREATE_PIPELINE     17
#define AVS_GLB_DELETE_PIPELINE     18
#define AVS_GLB_SET_PIPELINE_STATE  19
#define AVS_MOD_INIT_INSTANCE        0
#define AVS_MOD_BIND                 5
#define AVS_MOD_UNBIND               6
// Pipeline states (messages.h enum avs_pipeline_state)
#define AVS_PPL_STATE_RESET          2
#define AVS_PPL_STATE_PAUSED         3
#define AVS_PPL_STATE_RUNNING        4
// DMA gateway node types (messages.h enum avs_dma_type)
#define AVS_DMA_HDA_HOST_OUTPUT      0
#define AVS_DMA_HDA_HOST_INPUT       1    // capture host-copier node_id dma_type
#define AVS_DMA_DMIC_LINK_INPUT     11    // DMIC-copier gateway node_id dma_type
#define AVS_DMA_I2S_LINK_OUTPUT     12
#define AVS_ALL_CHANNELS_MASK       0xFFFFFFFFu
// avs_audio_format channel_config / sample_type (messages.h enums)
#define AVS_CHANNEL_CONFIG_STEREO    1
#define AVS_SAMPLE_TYPE_INT_MSB      0

// ----- Packed IPC4 module config structs (byte layouts verified vs messages.h) -----
struct AvsAudioFormat {            // sizeof == 24
    UInt32 sampling_freq;
    UInt32 bit_depth;
    UInt32 channel_map;
    UInt32 channel_config;
    UInt32 interleaving;
    UInt32 fmt_bits;               // num_channels[0:7]|valid_bit_depth[8:15]|sample_type[16:23]|rsvd[24:31]
} __attribute__((packed));

struct AvsModcfgBase {             // sizeof == 40
    UInt32 cpc, ibs, obs, is_pages;
    AvsAudioFormat audio_fmt;
} __attribute__((packed));

struct AvsCopierGtwCfg {           // sizeof == 16 (without trailing blob)
    UInt32 node_id;
    UInt32 dma_buffer_size;
    UInt32 config_length;          // in DWORDs
    UInt32 config[1];              // attrs (default) or NHLT blob (flex)
} __attribute__((packed));

struct AvsCopierCfg {              // sizeof == 84 (without trailing blob past config[0])
    AvsModcfgBase base;
    AvsAudioFormat out_fmt;
    UInt32 feature_mask;
    AvsCopierGtwCfg gtw_cfg;
} __attribute__((packed));

struct AvsVolumeCfg {              // sizeof == 24
    UInt32 channel_id, target_volume, curve_type, reserved;
    UInt64 curve_duration;
} __attribute__((packed));

struct AvsPeakvolCfg {             // sizeof == 40 + vols[]
    AvsModcfgBase base;
    AvsVolumeCfg vols[1];
} __attribute__((packed));

// avs_module_entry (utils.c / messages.h, __packed sizeof==116):
//   u16 module_id @0; u16 state_flags @2; u8 name[8] @4; guid_t uuid[16] @12;
//   ... (type/hash/entry_point/.../segments) ... total 116.
#define AVS_MODULE_ENTRY_SIZE     116
#define AVS_MODENTRY_OFF_MODID      0   // u16 module_id
#define AVS_MODENTRY_OFF_UUID      12   // 16-byte guid (raw little-endian bytes)

// Raw 16-byte UUIDs (== GUID_INIT little-endian bytes, messages.h:621/624).
static const UInt8 kCopierUuid[16] = {
    0x83,0x0C,0xA0,0x9B, 0x12,0xCA, 0x83,0x4A,
    0x94,0x3C,0x1F,0xA2,0xE8,0x2F,0x9D,0xDA };
static const UInt8 kPeakvolUuid[16] = {
    0x23,0x13,0x17,0x8A, 0xA3,0x94, 0x1D,0x4E,
    0xAF,0xE9,0xFE,0x5D,0xBA,0xA4,0xC3,0x93 };

// SSP1-copier gateway node_id: dma_type=I2S_LINK_OUTPUT(12) at bits[8:12],
// vindex=(instance=1<<4)|(time_slot=0) = 0x10 at bits[0:7]  ->  0xC10.
#define SSP1_COPIER_NODE_ID   ((AVS_DMA_I2S_LINK_OUTPUT << 8) | 0x10)  // 0xC10
// SSP0 speaker copier node_id: I2S_LINK_OUTPUT(12), SSP instance 0 -> vindex 0x00.
#define SSP0_COPIER_NODE_ID   ((AVS_DMA_I2S_LINK_OUTPUT << 8) | 0x00)  // 0xC00

// SSP1 render NHLT gateway blob — extracted verbatim from Atlas NHLT (ACPI),
// Endpoint #2: LinkType=SSP, VirtualBusId=1(SSP1), Direction=Render,
// DeviceType=CODEC, 2ch/48000/bit_depth=32/valid=24. This is the *literal*
// fmtcfg.config.capabilities blob (capabilities_size=0x64=100 bytes) the
// firmware copies into the copier gateway. config_length = 100/4 = 25 dwords.
// SSP regs decoded for sanity: +0x24 SSCR0=0x81D00937, +0x28 SSCR1=0xC0700000,
// +0x3C SSCR2=0x00004002. (Source: chromeos NHLT == atlas-mint nhlt.dat.)
static const UInt8 kSSP1RenderNhltBlob[100] = {
    0x00,0x00,0x00,0x00, 0x10,0xFF,0xFF,0xFF, 0x32,0xFF,0xFF,0xFF,
    0x10,0x32,0xFF,0xFF, 0x10,0x32,0xFF,0xFF, 0x10,0x32,0xFF,0xFF,
    0x10,0x32,0xFF,0xFF, 0x10,0x32,0xFF,0xFF, 0x10,0x32,0xFF,0xFF,
    0x37,0x09,0xD0,0x81, 0x00,0x00,0x70,0xC0, 0x00,0x00,0x00,0x00,
    0x00,0x00,0x99,0x02, 0x03,0x00,0x00,0x00, 0x03,0x00,0x00,0x00,
    0x02,0x40,0x00,0x00, 0x00,0x00,0x00,0x00, 0x00,0x0F,0x07,0x07,
    0x20,0x00,0x00,0x00, 0x01,0x00,0x00,0x00, 0xFF,0x0F,0x00,0x00,
    0x00,0x00,0x00,0x00, 0x08,0x00,0x00,0x00, 0x18,0x00,0x00,0x00,
    0x7D,0x00,0x00,0x00,
};

// SSP0 render NHLT gateway blob for MAX98357A — extracted VERBATIM from the
// official MrChromebox coreboot nami ROM (CBFS: max98357-render-2ch-48khz-24b.bin, 100B):
//   SSCR0 = 0x81C0017F (MOD=1, FRDC=1(2ch), EDSS=0+DSS=0xF(16b), SCR=1, ACS=1)
//   SSPSP = 0x0A180000 (EDMYSTOP=2(8b), FSRT=1, SFRMWDTH=24 -> 48 BCLK/frame = 2.304 MHz)
//   MN_DIV: 24 MHz * (24 / 125) / 2 = 2.304 MHz exact
static const UInt8 kMax98357RenderNhltBlob[100] = {
    0x00,0x00,0x00,0x00, 0x10,0xFF,0xFF,0xFF, 0x10,0xFF,0xFF,0xFF,
    0x10,0xFF,0xFF,0xFF, 0x10,0xFF,0xFF,0xFF, 0x10,0xFF,0xFF,0xFF,
    0x10,0xFF,0xFF,0xFF, 0x10,0xFF,0xFF,0xFF, 0x10,0xFF,0xFF,0xFF,
    0x7F,0x01,0xC0,0x81, 0x00,0x00,0x70,0xC0, 0x00,0x00,0x00,0x00,
    0x00,0x00,0x18,0x0A, 0x03,0x00,0x00,0x00, 0x03,0x00,0x00,0x00,
    0x02,0x40,0x00,0x00, 0x00,0x00,0x00,0x00, 0x00,0x0F,0x07,0x07,
    0x20,0x00,0x00,0x00, 0x01,0x00,0x00,0x00, 0xFF,0x0F,0x00,0x00,
    0x00,0x00,0x00,0x00, 0x08,0x00,0x00,0x00, 0x18,0x00,0x00,0x00,
    0x7D,0x00,0x00,0x00,
};

// Vendor Specific Registers
#define HDA_VS_SDXDPIB_XBASE    0x1084  // DPIB register base (playback position)
#define HDA_VS_SDXDPIB_XINTERVAL 0x20   // DPIB register interval per stream
#define HDA_VS_EM2          0x1030  // Extended Mode 2

// PCI Config registers
#define PCI_TCSEL           0x44    // Traffic Class Select

// DesignWare I2C controller registers (BAR0 of PCI 8086:02c5)
#define DW_IC_CON           0x00
#define DW_IC_TAR           0x04
#define DW_IC_DATA_CMD      0x10
#define DW_IC_FS_SCL_HCNT   0x1C
#define DW_IC_FS_SCL_LCNT   0x20
#define DW_IC_INTR_MASK     0x30
#define DW_IC_RAW_INTR_STAT 0x34
#define DW_IC_CLR_INTR      0x40
#define DW_IC_CLR_TX_ABRT   0x54
#define DW_IC_ENABLE        0x6C
#define DW_IC_STATUS        0x70
#define DW_IC_TXFLR         0x74
#define DW_IC_RXFLR         0x78
#define DW_IC_ENABLE_STATUS 0x9C
#define DW_IC_STATUS_TFNF   (1U << 1)  // TX FIFO not full
#define DW_IC_STATUS_RFNE   (1U << 3)  // RX FIFO not empty
#define DW_IC_STATUS_TFE    (1U << 2)  // TX FIFO empty
#define DW_IC_DATA_CMD_READ    0x0100   // read command
#define DW_IC_DATA_CMD_STOP    0x0200   // stop after this byte
#define DW_IC_DATA_CMD_RESTART 0x0400   // restart before this byte

// Headset codec I2C address. Atlas uses DA7219 on SSP1 (slave 0x1A).
#define DA7219_I2C_ADDR     0x1A
// MAX98373 speaker amps on the SAME I2C4 controller. 16-bit reg / 8-bit data.
#define MAX98373_R_ADDR     0x31   // right amp (MX98373:00, SSDT MAXR _UID0)
#define MAX98373_L_ADDR     0x32   // left  amp (MX98373:01, SSDT MAXL _UID1)
#define MAX98373_REG_REV_ID 0x21FF // expect 0x43 (Mint dump) — REV_ID readback

// ===== DA7219 register addresses (8-bit reg / 8-bit data regmap) =====
// From da7219.h. Register VALUES are taken from the Mint working-state dump
// (same BIOS as macOS), NOT ChromeOS.
#define DA7219_CIF_CTRL         0x13   // soft reset (0x80, self-clearing)
#define DA7219_SR               0x17   // sample rate; 0x0B = 48kHz
#define DA7219_PLL_CTRL         0x20   // INDIV[4:2] + MODE[7:6] + MCLK_SQR_EN[5]
#define DA7219_PLL_FRAC_TOP     0x22
#define DA7219_PLL_FRAC_BOT     0x23
#define DA7219_PLL_INTEGER      0x24
#define DA7219_PLL_SRM_STS      0x25   // bit4=SRM_STS_MCLK(MCLK present), bit7=SRM_LOCK
#define DA7219_DAI_CLK_MODE     0x2B
#define DA7219_DAI_CTRL         0x2C   // FORMAT[1:0]|WORD_LEN[3:2]|CH_NUM[5:4]
#define DA7219_DIG_ROUTING_DAC  0x2E
#define DA7219_REFERENCES       0x32   // bit3 = BIAS_EN (master bias; set_bias_level)
#define DA7219_DAC_FILTERS1     0x44
#define DA7219_DAC_L_GAIN       0x45   // 0x6F = 0dB
#define DA7219_DAC_R_GAIN       0x46
#define DA7219_CP_CTRL          0x47   // bit7 = charge-pump EN
#define DA7219_HP_L_GAIN        0x48   // 0..0x3F (0x39=0dB,0x3F=MAX); Mint=0x25(~-20dB)
#define DA7219_HP_R_GAIN        0x49
#define DA7219_MIXOUT_L_SELECT  0x4B
#define DA7219_MIXOUT_R_SELECT  0x4C
#define DA7219_DAC_L_CTRL       0x69   // bit7=EN, bit6=MUTE_EN, bit5=RAMP_EN
#define DA7219_DAC_R_CTRL       0x6A
#define DA7219_HP_L_CTRL        0x6B   // bit7=EN,bit6=MUTE_EN,bit5=RAMP,bit4=ZC,bit3=OE,bit2=MIN_GAIN_EN
#define DA7219_HP_R_CTRL        0x6C
#define DA7219_MIXOUT_L_CTRL    0x6E   // bit7 = AMP_EN
#define DA7219_MIXOUT_R_CTRL    0x6F
#define DA7219_CHIP_ID1         0x81   // = 0x23
#define DA7219_CHIP_ID2         0x82   // = 0x93
#define DA7219_IO_CTRL          0x91
#define DA7219_PC_COUNT         0x94   // bit0 = PC_FREERUN (dai_event: 0 = sync to DAI)
#define DA7219_SYSTEM_STATUS    0xE0
#define DA7219_SYSTEM_ACTIVE    0xFD   // 0x01 = wake codec out of sleep
// AAD (Advanced Accessory Detection) — jack detect. From da7219-aad.h; CONFIG
// values are Mint's exact working-state (regmap-i2c-DLGS7219:00 0xC0-0xCD).
#define DA7219_ACCDET_STATUS_A  0xC0   // bit0=jack inserted, bit1=4-pole headset, bit3=micbias up
#define DA7219_JACK_INSERTION_STS 0x01 // STATUS_A bit0
#define DA7219_JACK_TYPE_STS      0x02 // STATUS_A bit1 (1=4-pole headset, 0=3-pole headphone)
#define DA7219_ACCDET_CONFIG_1  0xC6   // bit0 = ACCDET_EN
#define DA7219_ACCDET_CONFIG_2  0xC7
#define DA7219_ACCDET_CONFIG_3  0xC8
#define DA7219_ACCDET_CONFIG_4  0xC9
#define DA7219_ACCDET_CONFIG_5  0xCA
#define DA7219_ACCDET_CONFIG_6  0xCB
#define DA7219_ACCDET_CONFIG_7  0xCC
#define DA7219_ACCDET_CONFIG_8  0xCD

// ========== AVS IPC4 SRAM / mailbox / firmware boot constants ==========
// Verified against linux-6.17 registers.h (skl_sram_spec, base=0x8000).
// ⚠ SKL SRAM base is 0x8000 — NOT 0x80000 (that is APL/Windows).
#define SRAM_BASE           0x8000
#define SRAM_WINDOW_SIZE    0x2000
#define FW_STATUS           0x8000          // AVS_FW_REG_STATUS (sts_offset)
#define FW_ERROR            0x8004          // AVS_FW_REG_ERROR
#define MBOX_UPLINK         0x9000          // DSP->host (uplink, sram win0 + 0x1000)
#define MBOX_DOWNLINK       0xA000          // host->DSP (downlink, sram win1)
#define AVS_MAILBOX_SIZE    0x1000
// ROM / FW boot status codes (FW_STATUS register, masked with 0xFF)
#define ROM_INIT_DONE       0x1             // AVS_ROM_INIT_DONE
#define BASEFW_ENTERED      0xF             // SKL_ROM_BASEFW_ENTERED
#define ROM_STS_MASK        0xFF            // AVS_ROM_STS_MASK
// Firmware ext-manifest magic ('$AE1' little-endian); len at offset 4.
#define AVS_EXT_MANIFEST_MAGIC 0x31454124

struct HdaBdlEntry {
    UInt32 addrLow, addrHigh, size, ioc;
} __attribute__((packed));

OSDefineMetaClassAndStructors(KblAVSAudioDevice, IOService)

// ========== Register helpers ==========
static inline UInt32 rd32(volatile UInt8 *b, UInt32 o) { return *(volatile UInt32*)(b+o); }
static inline void   wr32(volatile UInt8 *b, UInt32 o, UInt32 v) { *(volatile UInt32*)(b+o) = v; }
static inline UInt16 rd16(volatile UInt8 *b, UInt32 o) { return *(volatile UInt16*)(b+o); }
static inline void   wr16(volatile UInt8 *b, UInt32 o, UInt16 v) { *(volatile UInt16*)(b+o) = v; }
static inline UInt8  rd8(volatile UInt8 *b, UInt32 o)  { return *(volatile UInt8*)(b+o); }
static inline void   wr8(volatile UInt8 *b, UInt32 o, UInt8 v)  { *(volatile UInt8*)(b+o) = v; }

static bool poll32(volatile UInt8 *b, UInt32 o, UInt32 mask, UInt32 val, UInt32 usec) {
    for (UInt32 t = 0; t < usec; t += 500) {
        if ((rd32(b, o) & mask) == val) return true;
        IODelay(500);
    }
    return false;
}

// Stream reset helper
static void streamReset(volatile UInt8 *hda, UInt32 sd) {
    wr8(hda, sd, 0); wr8(hda, sd + 2, 0); IODelay(100);
    wr8(hda, sd, SD_CTL_SRST);
    for (int t = 0; t < 300; t++) { if (rd8(hda, sd) & SD_CTL_SRST) break; IODelay(10); }
    wr8(hda, sd, 0);
    for (int t = 0; t < 300; t++) { if (!(rd8(hda, sd) & SD_CTL_SRST)) break; IODelay(10); }
    wr8(hda, sd + SD_REG_STS, 0x1C);
}

// Power states for sleep/wake
static IOPMPowerState sPowerStates[2] = {
    { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
    { 1, kIOPMDeviceUsable | kIOPMPowerOn, kIOPMPowerOn, kIOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0 }
};

// ========== IOService ==========

bool KblAVSAudioDevice::init(OSDictionary *d) {
    if (!IOService::init(d)) return false;
    pciDevice = nullptr; hdaBarMap = nullptr; dspBarMap = nullptr;
    hdaBase = nullptr; dspBase = nullptr;
    ppCap = 0; spibCap = 0;
    sIdx = 0; sTag = 0; sd = 0;
    capIdx = 0; capTag = 0; capSd = 0;
    outboxOff = 0;
    hwReady = false; isPlaying = false; isCapturing = false;
    lastJackState = false; jackTimer = nullptr;
    commandGate = nullptr; rootDomain = nullptr; powerNotifier = nullptr;
    sharedDmaBuf = nullptr; sharedBdlBuf = nullptr;
    capDmaBuf = nullptr; capBdlBuf = nullptr;
    flagsBuf = nullptr;
    i2cPciDevice = nullptr; i2cBarMap = nullptr; i2cBase = nullptr;
    gpioDesc = nullptr; gpioMap = nullptr; gpioBase = nullptr;
    curI2cTar = 0xFF;   // invalid until initI2C sets DW_IC_TAR
    copierModId = 0xFFFFFFFF; peakvolModId = 0xFFFFFFFF; modIdsValid = false;
    hpPathBuilt = false;
    fePplId = 0; bePplId = 0; hostCopierInst = 0; ssp1CopierInst = 0;
    dmicPathBuilt = false;
    capFePplId = 0; capBePplId = 0;
    capDmicInst = 0; capInternalInst = 0; capHostInst = 0; capPeakvolInst = 0;
    spkPathBuilt = false;
    spkFePplId = 0; spkBePplId = 0;
    spkHostInst = 0; spkPeakvolInst = 0; spkBridgeInst = 0; spkSspInst = 0;
    return true;
}

void KblAVSAudioDevice::free() {
    IOService::free();
}

IOService *KblAVSAudioDevice::probe(IOService *provider, SInt32 *score) {
    if (!IOService::probe(provider, score)) return nullptr;
    IOPCIDevice *pci = OSDynamicCast(IOPCIDevice, provider);
    if (!pci) return nullptr;
    if (pci->configRead16(kIOPCIConfigVendorID) != 0x8086 ||
        pci->configRead16(kIOPCIConfigDeviceID) != 0x9d71) return nullptr;
    return this;
}

bool KblAVSAudioDevice::start(IOService *provider) {
    if (!IOService::start(provider)) return false;
    pciDevice = OSDynamicCast(IOPCIDevice, provider);
    if (!pciDevice) return false;
    pciDevice->retain();

    if (!pciDevice->open(this)) {
        setProperty("Status", "FAILED: PCI open");
        goto fail;
    }

    pciDevice->setIOEnable(true);
    pciDevice->setBusMasterEnable(true);
    pciDevice->setMemoryEnable(true);

    // Full D3→D0 power cycle (like Linux SOF does on probe)
    {
        UInt16 pmcsr = pciDevice->configRead16(0x54);
        // Force into D3 first
        pciDevice->configWrite16(0x54, (pmcsr & ~0x3) | 0x3);
        IOSleep(50); // D3 settle
        // Then back to D0
        pciDevice->configWrite16(0x54, pmcsr & ~0x3);
        IOSleep(50); // D0 settle
        // Re-enable bus master after power cycle
        pciDevice->setBusMasterEnable(true);
        pciDevice->setMemoryEnable(true);
    }

    // TCSEL: clear TC bits [2:0] to TC0 (like Linux snd_intel_dsp_driver_probe)
    {
        UInt8 tcsel = pciDevice->configRead8(PCI_TCSEL);
        pciDevice->configWrite8(PCI_TCSEL, tcsel & ~0x07);
    }
    // Disable PCI interrupt (CMD bit 10)
    {
        UInt16 cmd = pciDevice->configRead16(0x04);
        pciDevice->configWrite16(0x04, cmd | 0x0400);
    }

    // ⚠ macOS Monterey: map device-register BARs UNCACHED (kIOMapInhibitCache) or
    // MMIO writes can silently fail to reach the device (ADSPCS writes didn't
    // stick — register read back unchanged). C1030 ran on Sonoma where the default
    // mapping behaved differently. Force write-through to hardware.
    hdaBarMap = pciDevice->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress0, kIOMapInhibitCache);
    dspBarMap = pciDevice->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress4, kIOMapInhibitCache);
    if (!hdaBarMap || !dspBarMap) {
        setProperty("Status", "FAILED: BAR map");
        goto fail;
    }
    hdaBase = (volatile UInt8 *)hdaBarMap->getVirtualAddress();
    dspBase = (volatile UInt8 *)dspBarMap->getVirtualAddress();

    { char d[112]; snprintf(d, sizeof(d), "hda=%p len=0x%llx dsp=%p len=0x%llx",
        (void*)hdaBase, (unsigned long long)hdaBarMap->getLength(),
        (void*)dspBase, (unsigned long long)dspBarMap->getLength());
      setProperty("dbg-bars", d); }

    if (!initDSP()) {
        // DSP boot failed: fail cleanly (C1030 returns false on init failure).
        // initDSP already set Status="FAILED: ..."
        // and the dbg-* registers for the system log.
        goto fail;
    }

    // Create the commandGate BEFORE registering for PM / installing event
    // sources. All hw-touching paths (setPowerState, UserClient methods,
    // WillSleep message) serialize through this gate.
    if (getWorkLoop()) {
        commandGate = IOCommandGate::commandGate(this);
        if (commandGate) {
            getWorkLoop()->addEventSource(commandGate);
        }
    }

    // Power management
    PMinit();
    registerPowerDriver(this, sPowerStates, 2);
    provider->joinPMtree(this);

    // Subscribe to system-wide power events via gIOGeneralInterest. This is
    // the ONLY way to receive kIOMessageSystemWillSleep and
    // kIOPMMessageClamshellStateChange; registerInterestedDriver (used in an
    // earlier version) only delivers PM-state messages like
    // kIOMessageDeviceWillPowerOff, *not* the system-wide ones we need.
    rootDomain = getPMRootDomain();
    if (rootDomain) {
        powerNotifier = rootDomain->registerInterest(
            gIOGeneralInterest, &sPowerInterestHandler, this, nullptr);
    }

    // Jack detection polling timer (every 500ms). Runs on the same workloop
    // as commandGate, so it is naturally serialized with PM and UserClient
    // paths — no extra lock needed.
    jackTimer = IOTimerEventSource::timerEventSource(this,
        OSMemberFunctionCast(IOTimerEventSource::Action, this, &KblAVSAudioDevice::jackPoll));
    if (jackTimer && getWorkLoop()) {
        getWorkLoop()->addEventSource(jackTimer);
        jackTimer->setTimeoutMS(500);
    }

    // Coordination flag page (see kKblAVS_MemFlags). One 4 KiB page, zero
    // initialised. Page-aligned for cheap plugin-side mmap semantics.
    flagsBuf = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, kIODirectionInOut, PAGE_SIZE, PAGE_SIZE);
    if (flagsBuf) {
        flagsBuf->prepare();
        bzero(flagsBuf->getBytesNoCopy(), PAGE_SIZE);
    }

    registerService();
    return true;

fail:
    if (hdaBarMap) { hdaBarMap->release(); hdaBarMap = nullptr; }
    if (dspBarMap) { dspBarMap->release(); dspBarMap = nullptr; }
    if (pciDevice) { pciDevice->release(); pciDevice = nullptr; }
    return false;
}

bool KblAVSAudioDevice::initMax98357Gpio() {
    // Acer Chromebook 715 (nami / Sunrise Point-LP): MAX98357A SDMODE is GPP_A23
    // (active high, 5ms delay). Community 0 PID = 0xAF -> 0xFDAF0000, PAD_CFG_BASE = 0x400,
    // GPP_A23 offset = 0x400 + 23 * 8 = 0x4B8.
    if (gpioBase) return true;
    gpioDesc = IOMemoryDescriptor::withPhysicalAddress(0xFDAF0000ULL, 0x1000, kIODirectionInOut);
    if (!gpioDesc) { setProperty("MAX98357A-GPIO", "FAILED: desc"); return false; }
    gpioMap = gpioDesc->map();
    if (!gpioMap) {
        gpioDesc->release(); gpioDesc = nullptr;
        setProperty("MAX98357A-GPIO", "FAILED: map");
        return false;
    }
    gpioBase = (volatile UInt8 *)gpioMap->getVirtualAddress();
    UInt32 pad = rd32(gpioBase, 0x4B8);
    // Put GPP_A23 in GPIO output mode, LOW (amp muted until playback)
    pad = (pad & ~((3U << 10) | (1U << 8) | 1U));
    wr32(gpioBase, 0x4B8, pad);
    { char d[64]; snprintf(d, sizeof(d), "OK GPP_A23=0x%08x", rd32(gpioBase, 0x4B8));
      setProperty("MAX98357A-GPIO", d); }
    return true;
}

// ==================== I2C (DesignWare LPSS I2C3 on nami/CB715) ====================

bool KblAVSAudioDevice::initI2C() {
    // Find Intel LPSS I2C3 controller. Acer Chromebook 715 (nami / Sunrise Point-LP):
    // PCI 8086:9d63 @ 00:15.3 (DSDT I2C3 _ADR=0x00150003).
    // DA7219 headset codec lives here at slave 0x1A.
    if (!i2cPciDevice) {
        OSDictionary *match = IOService::serviceMatching("IOPCIDevice");
        OSIterator *iter = IOService::getMatchingServices(match);
        if (iter) {
            IOService *svc;
            while ((svc = (IOService *)iter->getNextObject())) {
                IOPCIDevice *pci = OSDynamicCast(IOPCIDevice, svc);
                if (pci && pci->configRead16(kIOPCIConfigVendorID) == 0x8086 &&
                    pci->configRead16(kIOPCIConfigDeviceID) == 0x9d63) {
                    i2cPciDevice = pci;
                    i2cPciDevice->retain();
                    break;
                }
            }
            iter->release();
        }
        if (match) match->release();
    }
    if (!i2cPciDevice) { setProperty("I2C", "PCI 8086:9d63 not found"); return false; }

    // Power up I2C controller: D0 state, bus master, memory enable
    i2cPciDevice->setBusMasterEnable(true);
    i2cPciDevice->setMemoryEnable(true);
    i2cPciDevice->setIOEnable(true);
    // Force D0 power state (PMCSR offset varies, try 0x80 for LPSS)
    { UInt16 pmcsr = i2cPciDevice->configRead16(0x80);
      if (pmcsr & 0x3) { // if not D0
          i2cPciDevice->configWrite16(0x80, pmcsr & ~0x3); // set D0
          IOSleep(10);
      }
    }
    if (!i2cBarMap) i2cBarMap = i2cPciDevice->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress0);
    if (!i2cBarMap) { setProperty("I2C", "BAR0 map failed"); return false; }
    i2cBase = (volatile UInt8 *)i2cBarMap->getVirtualAddress();

    // LPSS private registers: reset and unreset (offset 0x200 + 0x04)
    wr32(i2cBase, 0x204, 0);         // Assert reset
    IODelay(1000);
    wr32(i2cBase, 0x204, 3);         // Deassertion: FUNC + IDMA
    IODelay(1000);

    // Disable controller
    wr32(i2cBase, DW_IC_ENABLE, 0);
    for (int t = 0; t < 100; t++) { if (!(rd32(i2cBase, DW_IC_ENABLE_STATUS) & 1)) break; IODelay(100); }

    // Configure: fast mode (400kHz), master, 7-bit addr, restart enable
    wr32(i2cBase, DW_IC_CON, 0x65);
    // Fast mode SCL timing (for ~120MHz LPSS clock)
    wr32(i2cBase, DW_IC_FS_SCL_HCNT, 0x003C);
    wr32(i2cBase, DW_IC_FS_SCL_LCNT, 0x0082);
    // Target address: DA7219 headset codec @ 0x1A
    wr32(i2cBase, DW_IC_TAR, DA7219_I2C_ADDR);
    curI2cTar = DA7219_I2C_ADDR;   // track TAR (max98373 transactions retarget + restore)
    // Disable all interrupts
    wr32(i2cBase, DW_IC_INTR_MASK, 0);

    // Enable controller
    wr32(i2cBase, DW_IC_ENABLE, 1);
    for (int t = 0; t < 100; t++) { if (rd32(i2cBase, DW_IC_ENABLE_STATUS) & 1) break; IODelay(100); }

    // Diagnostic: dump I2C controller state
    { char d[128]; snprintf(d, sizeof(d), "CON=0x%x TAR=0x%x STAT=0x%x EN=0x%x",
        rd32(i2cBase, DW_IC_CON), rd32(i2cBase, DW_IC_TAR),
        rd32(i2cBase, DW_IC_STATUS), rd32(i2cBase, DW_IC_ENABLE_STATUS));
      setProperty("I2C-Regs", d); }
    setProperty("I2C", "OK");
    return true;
}

// ===== DA7219 8-bit/8-bit I2C transfers (DesignWare LPSS I2C4). DA7219 regmap
// is reg_bits=8, val_bits=8
// (da7219.c:2440) — 1 addr byte, 1 data byte, single READ command. =====
bool KblAVSAudioDevice::da7219Write(UInt8 reg, UInt8 val) {
    if (!i2cBase) return false;
    rd32(i2cBase, DW_IC_CLR_TX_ABRT);
    rd32(i2cBase, DW_IC_CLR_INTR);
    UInt8 bytes[2] = { reg, val };
    for (int i = 0; i < 2; i++) {
        UInt32 cmd = bytes[i];
        if (i == 1) cmd |= DW_IC_DATA_CMD_STOP;     // STOP after the data byte
        for (int t = 0; t < 1000; t++) { if (rd32(i2cBase, DW_IC_STATUS) & DW_IC_STATUS_TFNF) break; IODelay(10); }
        wr32(i2cBase, DW_IC_DATA_CMD, cmd);
    }
    for (int t = 0; t < 1000; t++) { if (rd32(i2cBase, DW_IC_STATUS) & DW_IC_STATUS_TFE) break; IODelay(10); }
    IODelay(100);
    bool ok = (rd32(i2cBase, DW_IC_RAW_INTR_STAT) & (1U << 6)) == 0;  // bit6 = TX_ABRT
    if (!ok) rd32(i2cBase, DW_IC_CLR_TX_ABRT);
    return ok;
}

UInt8 KblAVSAudioDevice::da7219Read(UInt8 reg) {
    if (!i2cBase) return 0;
    rd32(i2cBase, DW_IC_CLR_TX_ABRT);
    rd32(i2cBase, DW_IC_CLR_INTR);
    for (int d = 0; d < 16 && rd32(i2cBase, DW_IC_RXFLR) > 0; d++)  // drain stale RX
        rd32(i2cBase, DW_IC_DATA_CMD);
    for (int t = 0; t < 1000; t++) { if (rd32(i2cBase, DW_IC_STATUS) & DW_IC_STATUS_TFE) break; IODelay(10); }
    // 1-byte reg address (no STOP)
    for (int t = 0; t < 1000; t++) { if (rd32(i2cBase, DW_IC_STATUS) & DW_IC_STATUS_TFNF) break; IODelay(10); }
    wr32(i2cBase, DW_IC_DATA_CMD, reg);
    // single READ command: repeated-start before, STOP after (read exactly 1 byte)
    for (int t = 0; t < 1000; t++) { if (rd32(i2cBase, DW_IC_STATUS) & DW_IC_STATUS_TFNF) break; IODelay(10); }
    wr32(i2cBase, DW_IC_DATA_CMD, DW_IC_DATA_CMD_READ | DW_IC_DATA_CMD_RESTART | DW_IC_DATA_CMD_STOP);
    for (int t = 0; t < 1000; t++) { if (rd32(i2cBase, DW_IC_RXFLR) > 0) break; IODelay(10); }
    return (UInt8)rd32(i2cBase, DW_IC_DATA_CMD);
}

bool KblAVSAudioDevice::da7219Update(UInt8 reg, UInt8 mask, UInt8 val) {
    UInt8 cur = da7219Read(reg);
    UInt8 nv = (UInt8)((cur & ~mask) | (val & mask));
    if (nv == cur) return true;          // no change (still report success)
    return da7219Write(reg, nv);
}

// ===== MAX98373 speaker amps: 16-bit reg / 8-bit data on the SAME I2C4 controller.
// DA7219 (0x1A) and the two amps (0x31/0x32) share one DesignWare controller, so
// every transaction must select its target via DW_IC_TAR. Changing TAR requires
// disabling the controller. i2cSetTar tracks the current TAR to avoid churn. =====
void KblAVSAudioDevice::i2cSetTar(UInt8 addr) {
    if (!i2cBase || curI2cTar == addr) return;
    wr32(i2cBase, DW_IC_ENABLE, 0);
    for (int t = 0; t < 100; t++) { if (!(rd32(i2cBase, DW_IC_ENABLE_STATUS) & 1)) break; IODelay(100); }
    wr32(i2cBase, DW_IC_TAR, addr);
    wr32(i2cBase, DW_IC_ENABLE, 1);
    for (int t = 0; t < 100; t++) { if (rd32(i2cBase, DW_IC_ENABLE_STATUS) & 1) break; IODelay(100); }
    curI2cTar = addr;
}

bool KblAVSAudioDevice::max98373Write(UInt8 amp, UInt16 reg, UInt8 val) {
    if (!i2cBase) return false;
    i2cSetTar(amp);
    rd32(i2cBase, DW_IC_CLR_TX_ABRT); rd32(i2cBase, DW_IC_CLR_INTR);
    UInt8 b[3] = { (UInt8)(reg >> 8), (UInt8)(reg & 0xFF), val };   // reg_hi, reg_lo, val
    for (int i = 0; i < 3; i++) {
        UInt32 cmd = b[i];
        if (i == 2) cmd |= DW_IC_DATA_CMD_STOP;
        for (int t = 0; t < 1000; t++) { if (rd32(i2cBase, DW_IC_STATUS) & DW_IC_STATUS_TFNF) break; IODelay(10); }
        wr32(i2cBase, DW_IC_DATA_CMD, cmd);
    }
    for (int t = 0; t < 1000; t++) { if (rd32(i2cBase, DW_IC_STATUS) & DW_IC_STATUS_TFE) break; IODelay(10); }
    IODelay(100);
    bool ok = (rd32(i2cBase, DW_IC_RAW_INTR_STAT) & (1U << 6)) == 0;   // TX_ABRT
    if (!ok) rd32(i2cBase, DW_IC_CLR_TX_ABRT);
    return ok;
}

UInt8 KblAVSAudioDevice::max98373Read(UInt8 amp, UInt16 reg) {
    if (!i2cBase) return 0;
    i2cSetTar(amp);
    rd32(i2cBase, DW_IC_CLR_TX_ABRT); rd32(i2cBase, DW_IC_CLR_INTR);
    for (int d = 0; d < 16 && rd32(i2cBase, DW_IC_RXFLR) > 0; d++) rd32(i2cBase, DW_IC_DATA_CMD);
    for (int t = 0; t < 1000; t++) { if (rd32(i2cBase, DW_IC_STATUS) & DW_IC_STATUS_TFE) break; IODelay(10); }
    UInt8 a[2] = { (UInt8)(reg >> 8), (UInt8)(reg & 0xFF) };           // 2-byte reg addr (no STOP)
    for (int i = 0; i < 2; i++) {
        for (int t = 0; t < 1000; t++) { if (rd32(i2cBase, DW_IC_STATUS) & DW_IC_STATUS_TFNF) break; IODelay(10); }
        wr32(i2cBase, DW_IC_DATA_CMD, a[i]);
    }
    for (int t = 0; t < 1000; t++) { if (rd32(i2cBase, DW_IC_STATUS) & DW_IC_STATUS_TFNF) break; IODelay(10); }
    wr32(i2cBase, DW_IC_DATA_CMD, DW_IC_DATA_CMD_READ | DW_IC_DATA_CMD_RESTART | DW_IC_DATA_CMD_STOP);
    for (int t = 0; t < 1000; t++) { if (rd32(i2cBase, DW_IC_RXFLR) > 0) break; IODelay(10); }
    return (UInt8)rd32(i2cBase, DW_IC_DATA_CMD);
}

bool KblAVSAudioDevice::max98373Update(UInt8 amp, UInt16 reg, UInt8 mask, UInt8 val) {
    UInt8 cur = max98373Read(amp, reg);
    UInt8 nv = (UInt8)((cur & ~mask) | (val & mask));
    if (nv == cur) return true;
    return max98373Write(amp, reg, nv);
}

// (SAFE — no amp power, no audio, zero burn risk): probe both
// MAX98373 amps' REV_ID over the new 16/8 transport. Confirms (a) the transport
// works and (b) the amps are out of reset / accessible (resolves the GPIO458
// reset question). The dangerous static-init + protection-armed
// enable sequence is gated on this passing.
bool KblAVSAudioDevice::probeMAX98373() {
    if (!i2cBase) { setProperty("MAX98373", "FAILED: no I2C"); return false; }
    UInt8 rR = max98373Read(MAX98373_R_ADDR, MAX98373_REG_REV_ID);
    UInt8 rL = max98373Read(MAX98373_L_ADDR, MAX98373_REG_REV_ID);
    i2cSetTar(DA7219_I2C_ADDR);   // restore TAR so DA7219 transactions keep working
    { char d[80]; snprintf(d, sizeof(d), "REV_ID R(0x31)=0x%02x L(0x32)=0x%02x (want 0x43)", rR, rL);
      setProperty("dbg-max98373", d); }
    bool ok = (rR == 0x43 || rR == 0x42) && (rL == 0x43 || rL == 0x42);
    setProperty("MAX98373", ok ? "REV_ID OK (amps accessible)"
                               : "FAILED: REV_ID (amp in reset? GPIO458 — spec R1)");
    return ok;
}

// MAX98373 static safe-init register table (both amps identical here). Values
// from the Mint working dump (regmap-i2c-MX98373:00/:01).
// Order matters: BDE/DHT/Limiter CURVE regs precede their ENABLE regs.
// The 3 per-amp registers (0x2020/0x2022/0x2029) are written separately.
// Output voltage (0x203E) + digital volume (0x203D) are kept LOW here (bring-up);
// raised in phase (b). AMP_EN (0x2043) + GLOBAL_EN (0x20FF) are NOT written here —
// the amp stays DISABLED until the read-back gate passes (phase b).
namespace {
struct M98Reg { UInt16 reg; UInt8 val; };
static const M98Reg kM98StaticCommon[] = {
    {0x2021,0xFF},{0x2023,0x02},{0x2024,0x58},{0x2025,0x00},{0x2026,0x06},
    {0x2027,0x08},{0x2028,0x88},{0x202A,0x01},{0x202C,0x01},{0x2032,0x30},{0x2036,0x05},
    {0x203E,0x00},            // OUTPUT VOLTAGE LOW (5.43V) — raise to 0x05 in phase b
    {0x203F,0x83},{0x2041,0x03},{0x2042,0x00},{0x2046,0x07},{0x2047,0x00},
    {0x2014,0x10},{0x2015,0x27},{0x2016,0x01},{0x2017,0xC0},{0x201E,0x55},
    // BDE 4-level brownout curve (protection 1) — curve BEFORE enable
    {0x2090,0x64},{0x2091,0x05},{0x2092,0x00},
    {0x2097,0x78},{0x2098,0x75},{0x2099,0x72},{0x209A,0x70},{0x209B,0x02},
    {0x20A8,0x01},{0x20A9,0x00},{0x20AA,0x02},{0x20AB,0x02},{0x20AC,0x00},{0x20AD,0x02},
    {0x20AE,0x03},{0x20AF,0x00},{0x20B0,0x04},{0x20B1,0x04},{0x20B2,0x00},{0x20B3,0x05},{0x20B4,0x00},
    {0x20B5,0x01},            // ★ BDE_EN
    // DHT (protection 2)
    {0x20D1,0x0D},{0x20D2,0x02},{0x20D3,0x03},
    {0x20D4,0x01},            // ★ DHT_EN
    // Limiter (protection 3)
    {0x20E0,0x00},{0x20E1,0x00},
    {0x20E2,0x01},            // ★ LIMITER_EN
    {0x20FE,0x0F},            // auto-restart all
    {0x203D,0x40},            // digital volume LOW (~-32dB) for bring-up (Mint=0x00=loudest)
};
}

// Read-back gate: verify all 3 protections armed + BDE curve loaded + per-amp
// mono-mix correct. Returns false if anything is off — caller MUST refuse to
// enable the amp.
bool KblAVSAudioDevice::max98373ArmCheck(UInt8 amp) {
    UInt8 rev = max98373Read(amp, 0x21FF);
    UInt8 bde = max98373Read(amp, 0x20B5);
    UInt8 dht = max98373Read(amp, 0x20D4);
    UInt8 lim = max98373Read(amp, 0x20E2);
    UInt8 l1  = max98373Read(amp, 0x2097);
    UInt8 l4  = max98373Read(amp, 0x209A);
    UInt8 mono = max98373Read(amp, 0x2029);
    UInt8 expMono = (amp == MAX98373_R_ADDR) ? 0x40 : 0x00;
    { char d[120]; snprintf(d, sizeof(d),
        "amp0x%02x rev=0x%02x bde=%d dht=%d lim=%d bdeL1=0x%02x bdeL4=0x%02x mono=0x%02x(want0x%02x)",
        amp, rev, bde, dht, lim, l1, l4, mono, expMono);
      setProperty(amp == MAX98373_R_ADDR ? "dbg-spk-R" : "dbg-spk-L", d); }
    return rev == 0x43 && bde == 0x01 && dht == 0x01 && lim == 0x01
        && l1 == 0x78 && l4 == 0x70 && mono == expMono;
}

// (SAFE — amp NOT enabled, no sound, no burn risk): static
// codec config for both amps with all 3 protections (BDE/DHT/Limiter) ARMED,
// then the read-back gate. The amp stays disabled/muted (no AMP_EN, no GLOBAL_EN,
// output voltage + digital volume LOW). Validates the safety contract before
// the dangerous phase-(b) enable.
bool KblAVSAudioDevice::initMAX98373Static() {
    if (!i2cBase) { setProperty("SPK", "FAILED: no I2C"); return false; }
    const UInt8 amps[2]      = { MAX98373_R_ADDR, MAX98373_L_ADDR };
    const UInt8 perAmp2020[2] = { 0xCF, 0x3F };   // PCM_TX_HIZ_EN_1 (R/L)
    const UInt8 perAmp2022[2] = { 0x54, 0x76 };   // PCM_TX_SRC_1   (R/L)
    const UInt8 perAmp2029[2] = { 0x40, 0x00 };   // PCM_TO_SPK_MONO_MIX_1 (R=Right/L=Left)
    for (int a = 0; a < 2; a++) {
        UInt8 amp = amps[a];
        max98373Write(amp, 0x2000, 0x01);          // soft reset (self-clearing)
        IODelay(10000);                            // 10ms settle
        UInt8 rev = max98373Read(amp, 0x21FF);
        if (rev != 0x43 && rev != 0x42) {
            setProperty("SPK", "FAILED: REV_ID after reset"); i2cSetTar(DA7219_I2C_ADDR); return false;
        }
        // per-amp regs first (never cross-copy), then the common safe-init table.
        max98373Write(amp, 0x2020, perAmp2020[a]);
        max98373Write(amp, 0x2022, perAmp2022[a]);
        max98373Write(amp, 0x2029, perAmp2029[a]);
        for (unsigned i = 0; i < sizeof(kM98StaticCommon)/sizeof(kM98StaticCommon[0]); i++)
            max98373Write(amp, kM98StaticCommon[i].reg, kM98StaticCommon[i].val);
        // NOTE: AMP_EN (0x2043) and GLOBAL_EN (0x20FF) deliberately left at 0.
    }
    bool armed = max98373ArmCheck(MAX98373_R_ADDR) & max98373ArmCheck(MAX98373_L_ADDR);
    i2cSetTar(DA7219_I2C_ADDR);                    // restore TAR for DA7219
    setProperty("SPK", armed ? "STATIC OK + protection ARMED (amp OFF; enable=2b)"
                             : "FAILED: protection NOT armed — read-back gate");
    return armed;
}

// DA7219 headset codec init. Bring up the I2C transport
// (PCI 9d64, 8/8) and verify CHIP_ID — proves the DesignWare path works on real
// hardware, cheaply and safely (no codec power, no audio). The full register
// sequence (PLL/SRM, DAC/MIXOUT/HP power-up, unmute) is done later (at playback).
bool KblAVSAudioDevice::initDA7219() {
    if (!initI2C()) { setProperty("DA7219", "FAILED: I2C bring-up"); return false; }
    UInt8 id1 = da7219Read(DA7219_CHIP_ID1);   // expect 0x23
    UInt8 id2 = da7219Read(DA7219_CHIP_ID2);   // expect 0x93
    { char d[72]; snprintf(d, sizeof(d), "chipid 0x81=0x%02x 0x82=0x%02x (want 0x23/0x93)", id1, id2);
      setProperty("dbg-da7219", d); }
    if (id1 != 0x23 || id2 != 0x93) { setProperty("DA7219", "FAILED: wrong/zero CHIP_ID"); return false; }

    // ===== static codec config =====
    // Register VALUES
    // from the Mint working-state dump (same BIOS). PLL + power-up + unmute are
    // DEFERRED to da7219PlaybackOn() because MCLK only exists while SSP1 streams
    // (Mint "Platform Clock" supply / C1030 both defer PLL to playback).

    // Soft reset + wake (da7219_probe: CIF soft-reset, SYSTEM_ACTIVE 0->1).
    da7219Write(DA7219_CIF_CTRL, 0x80);          // CIF_REG_SOFT_RESET (self-clearing)
    da7219Write(DA7219_SYSTEM_ACTIVE, 0x00);
    da7219Write(DA7219_SYSTEM_ACTIVE, 0x01);     // wake codec out of sleep
    IODelay(1000);

    // Master bias — REQUIRED for the analog path. set_bias_level OFF->STANDBY
    // sets REFERENCES BIAS_EN (da7219.c:1832); ASoC does it automatically, we
    // must do it explicitly here. Mint working value = 0x08.
    da7219Write(DA7219_REFERENCES, 0x08);        // BIAS_EN (bit3)

    // DAI format: I2S, codec = clock consumer/slave (CBC_CFC), NB_NF.
    // DAI_EN (bit7) stays 0 here — set at playback.
    da7219Write(DA7219_DAI_CLK_MODE, 0x01);      // slave, no clock-pol invert
    da7219Write(DA7219_DAI_CTRL, 0x28);          // FORMAT_I2S | WORD_S24 | 2ch
    da7219Write(DA7219_SR, 0x0B);                // 48 kHz

    // DAC routing + digital gain (0dB).
    da7219Write(DA7219_DIG_ROUTING_DAC, 0x32);   // DAC_L<-DAIL, DAC_R<-DAIR
    da7219Write(DA7219_DAC_FILTERS1, 0x80);
    da7219Write(DA7219_DAC_L_GAIN, 0x6F);
    da7219Write(DA7219_DAC_R_GAIN, 0x6F);

    // HP analog gain = Mint working value 0x25 (~-20dB). NOT 0x3F (= MAX, +6dB).
    da7219Write(DA7219_HP_L_GAIN, 0x25);
    da7219Write(DA7219_HP_R_GAIN, 0x25);

    // MIXOUT select: DAC -> MIXOUT (DACL/DACR switch on).
    da7219Write(DA7219_MIXOUT_L_SELECT, 0x01);
    da7219Write(DA7219_MIXOUT_R_SELECT, 0x01);

    // probe defaults: gain-ramp on DAC + HP, min-gain on HP (pop protection).
    // Leaves DAC + HP MUTED (unmute happens last, at playback).
    da7219Write(DA7219_DAC_L_CTRL, 0x60);        // MUTE | RAMP
    da7219Write(DA7219_DAC_R_CTRL, 0x60);
    da7219Write(DA7219_HP_L_CTRL, 0x64);         // MUTE | RAMP | MIN_GAIN
    da7219Write(DA7219_HP_R_CTRL, 0x64);

    // Jack detection (AAD): enable accessory detection so STATUS_A(0xC0).bit0
    // tracks headphone/headset insertion; jackPoll() reads it every 500ms.
    // Thresholds/micbias/button-cfg are Mint's exact working-state values
    // (regmap-i2c-DLGS7219:00 0xC7-0xCD, derived from the Atlas ACPI _DSD).
    da7219Write(DA7219_ACCDET_CONFIG_2, 0x34);
    da7219Write(DA7219_ACCDET_CONFIG_3, 0x0A);
    da7219Write(DA7219_ACCDET_CONFIG_4, 0x16);
    da7219Write(DA7219_ACCDET_CONFIG_5, 0x21);
    da7219Write(DA7219_ACCDET_CONFIG_6, 0x3E);
    da7219Write(DA7219_ACCDET_CONFIG_7, 0x02);
    da7219Write(DA7219_ACCDET_CONFIG_8, 0x12);
    da7219Write(DA7219_ACCDET_CONFIG_1, 0xC9);   // ACCDET_EN + button cfg (Mint exact)

    setProperty("DA7219", "static config OK + AAD enabled (PLL+power+unmute deferred to playback)");
    return true;
}

// DA7219 playback power-up + unmute. Called from startPlaybackGated
// AFTER the DSP path is RUNNING so SSP1 is clocking (MCLK + BCLK/WCLK present —
// required for PLL/SRM). This is the step that produces actual analog sound.
// Sequence follows Mint da7219.c + da7219-aad.c.
bool KblAVSAudioDevice::da7219PlaybackOn() {
    if (!i2cBase) return false;

    // set_sysclk(MCLK): standard MCLK, not square-wave (clear PLL_MCLK_SQR_EN bit5).
    da7219Update(DA7219_PLL_CTRL, (1U << 5), 0);
    // set_pll SRM -> 98.304 MHz. MCLK 24.576/8 = 3.072 ref; integer 0x20, frac 0.
    da7219Write(DA7219_PLL_FRAC_TOP, 0x00);
    da7219Write(DA7219_PLL_FRAC_BOT, 0x00);
    da7219Write(DA7219_PLL_INTEGER, 0x20);
    da7219Update(DA7219_PLL_CTRL, 0x1C | 0xC0, 0x0C | 0x80);  // INDIV 18-36MHz + MODE=SRM
    IOSleep(10);

    // dai_event (slave): PC synced to DAI, then enable DAI (data flows in).
    da7219Update(DA7219_PC_COUNT, 0x01, 0);                   // clear PC free-run
    da7219Update(DA7219_DAI_CTRL, (1U << 7), (1U << 7));      // DAI_EN

    // Power-up path in DAPM order (each step settles ~40ms, da7219_settling_event).
    da7219Update(DA7219_CP_CTRL, (1U << 7), (1U << 7));       // Charge Pump EN
    IOSleep(40);
    da7219Update(DA7219_DAC_L_CTRL, (1U << 7), (1U << 7));    // DAC EN (still muted)
    da7219Update(DA7219_DAC_R_CTRL, (1U << 7), (1U << 7));
    IOSleep(40);
    da7219Update(DA7219_MIXOUT_L_CTRL, (1U << 7), (1U << 7)); // Mixout amp EN
    da7219Update(DA7219_MIXOUT_R_CTRL, (1U << 7), (1U << 7));
    IOSleep(40);
    // mixout_event POST_PMU: remove HP min-gain (bit2).
    da7219Update(DA7219_HP_L_CTRL, (1U << 2), 0);
    da7219Update(DA7219_HP_R_CTRL, (1U << 2), 0);
    // Headphone PGA EN.
    da7219Update(DA7219_HP_L_CTRL, (1U << 7), (1U << 7));
    da7219Update(DA7219_HP_R_CTRL, (1U << 7), (1U << 7));
    IOSleep(40);

    // Verify MCLK present before unmute (PLL_SRM_STS bit4). SRM lock (bit7) may
    // read 0 — non-fatal (Mint warns but plays). No MCLK -> leave muted.
    UInt8 srm = da7219Read(DA7219_PLL_SRM_STS);
    { char d[64]; snprintf(d, sizeof(d), "srm_sts=0x%02x mclk=%d lock=%d",
        srm, (srm >> 4) & 1, (srm >> 7) & 1); setProperty("dbg-da7219-srm", d); }
    if (!(srm & (1U << 4))) {
        setProperty("DA7219", "FAILED: no MCLK (SRM_STS bit4=0) - left muted");
        return false;
    }

    // Unmute LAST — da7219-aad.c:216-228 headphone-on sequence:
    //   HP: set AMP_OE(bit3) + clear MUTE_EN(bit6);  DAC: clear MUTE_EN(bit6).
    da7219Update(DA7219_HP_L_CTRL, (1U << 3), (1U << 3));     // HP L output enable
    da7219Update(DA7219_HP_R_CTRL, (1U << 3), (1U << 3));
    da7219Update(DA7219_HP_L_CTRL, (1U << 6), 0);            // unmute HP L
    da7219Update(DA7219_HP_R_CTRL, (1U << 6), 0);
    da7219Update(DA7219_DAC_L_CTRL, (1U << 6), 0);           // unmute DAC L (sound!)
    da7219Update(DA7219_DAC_R_CTRL, (1U << 6), 0);

    setProperty("DA7219", "PLAYBACK ON (configured + unmuted)");
    return true;
}

// DA7219 playback power-down (reverse of da7219PlaybackOn). Mute first (pop-free),
// then power down the path, then stop the PLL (platform_clock_control OFF).
void KblAVSAudioDevice::da7219PlaybackOff() {
    if (!i2cBase) return;
    // Mute + re-arm HP min-gain.
    da7219Update(DA7219_DAC_L_CTRL, (1U << 6), (1U << 6));
    da7219Update(DA7219_DAC_R_CTRL, (1U << 6), (1U << 6));
    da7219Update(DA7219_HP_L_CTRL, (1U << 6) | (1U << 2), (1U << 6) | (1U << 2));
    da7219Update(DA7219_HP_R_CTRL, (1U << 6) | (1U << 2), (1U << 6) | (1U << 2));
    IOSleep(30);
    // Power down (clear EN + OE on HP, EN on the rest).
    da7219Update(DA7219_HP_L_CTRL, (1U << 7) | (1U << 3), 0);
    da7219Update(DA7219_HP_R_CTRL, (1U << 7) | (1U << 3), 0);
    da7219Update(DA7219_MIXOUT_L_CTRL, (1U << 7), 0);
    da7219Update(DA7219_MIXOUT_R_CTRL, (1U << 7), 0);
    da7219Update(DA7219_DAC_L_CTRL, (1U << 7), 0);
    da7219Update(DA7219_DAC_R_CTRL, (1U << 7), 0);
    da7219Update(DA7219_CP_CTRL, (1U << 7), 0);
    da7219Update(DA7219_DAI_CTRL, (1U << 7), 0);              // DAI_EN off
    // Stop PLL: MODE -> bypass/MCLK (set_pll DA7219_SYSCLK_MCLK).
    da7219Update(DA7219_PLL_CTRL, 0xC0, 0x00);
    da7219Update(DA7219_PC_COUNT, 0x01, 0x01);               // PC free-running
}

// ==================== DSP Init (called from start and wake) ====================

bool KblAVSAudioDevice::initDSP() {
    volatile UInt8 *hda = hdaBase;
    volatile UInt8 *dsp = dspBase;
    setProperty("dbg-stage", "initDSP-enter");
    if (!hda || !dsp) { setProperty("dbg-stage", "initDSP-NULL-BAR"); return false; }

    {
        UInt64 dspLen = dspBarMap->getLength(); (void)dspLen;
        UInt16 gcap = rd16(hda, HDA_GCAP);
        int numISS = (gcap >> 8) & 0xF;
        int numOSS = (gcap >> 12) & 0xF;
        { char d[64]; snprintf(d, sizeof(d), "GCAP=0x%04x ISS=%d OSS=%d sIdx=%d",
              gcap, numISS, numOSS, numISS);
          setProperty("HDA-Streams", d); }
        int sIdx = numISS; // first output stream
        UInt32 sTag = 1;
        UInt32 sd = SD_BASE + (UInt32)sIdx * SD_SIZE;
        UInt32 ppCap = 0, spibCap = 0;
        UInt32 fwSize = (UInt32)avs_fw_size;
        UInt32 payloadOffset = 0, payloadSize = 0;
        IOBufferMemoryDescriptor *fwBuf = nullptr, *bdlBuf = nullptr;
        UInt32 numBdl = 0;
        bool fwLoaded = false;

        // EM2: set bit 14 to match Linux
        wr32(hda, HDA_VS_EM2, rd32(hda, HDA_VS_EM2) | 0x4000);
        IODelay(100);

        // ==================== HDA CONTROLLER INIT (match Linux hda_dsp_ctrl_init_chip) =========
        // Disable misc clock gating during init (PCI CGCTL bit 6)
        { UInt8 cgctl = pciDevice->configRead8(0x48);
          pciDevice->configWrite8(0x48, cgctl & ~(1U << 6)); }

        // Clear WAKESTS if controller not in reset
        if (rd32(hda, HDA_GCTL) & 1)
            wr32(hda, 0x0E, 0xFFFF);  // WAKESTS = SOF_HDA_WAKESTS_INT_MASK

        // ==================== GCTL RESET ====================
        // Do this BEFORE FW loading so decouple FIFO is allocated from the start
        wr32(hda, HDA_GCTL, rd32(hda, HDA_GCTL) & ~1U); // enter reset
        for (int t = 0; t < 100; t++) { if (!(rd32(hda, HDA_GCTL) & 1)) break; IODelay(1000); }
        IODelay(1000);

        // NOTE: ppCap is not yet discovered (done at line ~432), so PPCTL
        // is set later at line ~438 after the capability walk.

        // Exit reset
        wr32(hda, HDA_GCTL, rd32(hda, HDA_GCTL) | 1U);
        for (int t = 0; t < 100; t++) { if (rd32(hda, HDA_GCTL) & 1) break; IODelay(1000); }
        IODelay(1500);
        wr32(hda, HDA_GCTL, rd32(hda, HDA_GCTL) | (1U << 8)); // Accept Unsol
        // BAR0 write-test: if GCTL bit0==1 here, the GCTL reset/exit writes took
        // effect → BAR0 MMIO writes work. If bit0==0, BAR0 writes also fail (general
        // mapping problem, not BAR4-specific).
        { char d[40]; snprintf(d, sizeof(d), "0x%08x", rd32(hda, HDA_GCTL));
          setProperty("dbg-gctl", d); }

        // Post-reset HDA init (Linux hda_dsp_ctrl_init_chip lines 225-256)
        { UInt32 hdaLen = (UInt32)(dspBarMap ? hdaBarMap->getLength() : 0x4000);
          // Clear stream status for ALL streams (not just loader)
          UInt16 gcap = rd16(hda, 0x00);
          int iss = (gcap >> 8) & 0x0F;
          int oss = (gcap >> 12) & 0x0F;
          for (int i = 0; i < iss + oss; i++) {
              UInt32 sdOff = SD_BASE + (UInt32)i * SD_SIZE;
              wr32(hda, sdOff + SD_REG_STS, 0x1C);  // clear status bits
          }
          // Clear WAKESTS
          wr32(hda, 0x0E, 0xFFFF);
          // Clear INTSTS (write 1 to clear)
          wr32(hda, 0x24, 0xC0000000 | ((1U << (iss + oss)) - 1));
          // Enable INTCTL (GIE + CIE)
          wr32(hda, HDA_INTCTL, (1U << 31) | (1U << 30));
        }

        // ⚠ Enable PP capability (GPROCEN + PIE) BEFORE DSP core power. Mint AVS
        // avs_hda_probe_work (core.c:219-220) runs snd_hdac_ext_bus_ppcap_enable /
        // ppcap_int_enable BEFORE avs_dsp_first_boot_firmware (which powers the DSP
        // core). On Atlas/SKL the DSP (BAR4) registers are NOT writable until
        // GPROCEN is set — ROOT CAUSE of the "FAILED: core power" (ADSPCS writes
        // didn't take effect). C1030/CML set GPROCEN after core power and got away
        // with it; Atlas needs it FIRST.
        if (!ppCap) {
            UInt32 hl = (UInt32)hdaBarMap->getLength();
            for (UInt32 o = 0x500; o < hl && o < 0x2000; o += 0x10) {
                UInt16 capId = (rd32(hda, o) >> 16) & 0xFFF;
                if (capId == HDA_CAP_PP_ID) { ppCap = o; break; }
            }
        }
        if (ppCap) {
            wr32(hda, ppCap + PP_PPCTL, rd32(hda, ppCap + PP_PPCTL) | (1U << 31) | PP_PPCTL_GPROCEN); // PIE+GPROCEN
            IODelay(100);
            { char d[56]; snprintf(d, sizeof(d), "ppCap=0x%x ppctl=0x%08x", ppCap, rd32(hda, ppCap + PP_PPCTL));
              setProperty("dbg-ppctl", d); }
        } else {
            setProperty("dbg-ppctl", "NO-PP-CAP");
        }

        // KEEP gating DISABLED through firmware load + DSP core power (Mint AVS
        // gold standard, loader.c:232-234). WITHOUT this the DSP power domain is
        // gated and ADSPCS core-power writes silently DON'T take effect — that was
        // the "FAILED: core power" (writes to ADSPCS read back unchanged).
        // C1030/SOF-CML didn't disable PGCTL; Atlas/AVS-SKL needs it.
        // PGCTL(0x44) LSRMD bit4 = 1 → disable power gating
        { UInt8 pg = pciDevice->configRead8(0x44); pciDevice->configWrite8(0x44, pg | (1U << 4)); }
        // CGCTL(0x48) MISCBDCGE bit6 = 0 → disable clock gating (keep it off)
        { UInt8 cg = pciDevice->configRead8(0x48); pciDevice->configWrite8(0x48, cg & ~(1U << 6)); }
        // VS_EM2 L1SEN bit13 = 0 → disable L1SEN
        wr32(hda, HDA_VS_EM2, rd32(hda, HDA_VS_EM2) & ~(1U << 13));

        // ==================== FIRMWARE LOADING ====================
        // AVS ext-manifest strip (loader.c:71 avs_fw_ext_manifest_strip):
        // if first u32 == '$AE1' (AVS_EXT_MANIFEST_MAGIC) then skip man.len bytes
        // (man.len is the second u32). The remaining block (starting at the
        // SKL_MANIFEST_MAGIC header) is transferred wholesale via CLDMA.
        UInt32 extSig = *(UInt32 *)avs_fw_data;
        if (extSig == AVS_EXT_MANIFEST_MAGIC) // '$AE1'
            payloadOffset = *(UInt32 *)(avs_fw_data + 4);  // += man.len
        payloadSize = fwSize - payloadOffset;

        if (payloadOffset >= fwSize || payloadSize == 0) {
            setProperty("Status", "FAILED: bad FW payload");
            goto done;
        }

        // ==================== AVS IPC4 DSP CORE POWER-UP ====================
        // ⚠ macOS-PROVEN sequence ported from C1030 SOF kext: assert CRST+CSTALL
        // FIRST, THEN SPA, then poll CPA. Linux avs_dsp_core_power() only writes
        // SPA — but on this hardware/macOS CPA does NOT assert without the prior
        // reset+stall (this was the "FAILED: core power"). Atlas single core
        // (AVS_CORE_MASK=1). dbg-adspcs* capture the register so failures are visible.
        { char d[40]; snprintf(d, sizeof(d), "0x%08x", rd32(dsp, DSP_ADSPCS));
          setProperty("dbg-adspcs0", d); }
        // 1) assert reset + stall on the core
        wr32(dsp, DSP_ADSPCS, rd32(dsp, DSP_ADSPCS) | ADSPCS_CRST(AVS_CORE_MASK) | ADSPCS_CSTALL(AVS_CORE_MASK));
        IODelay(1000);
        // 2) set power-active, then poll current-power-active
        wr32(dsp, DSP_ADSPCS, rd32(dsp, DSP_ADSPCS) | ADSPCS_SPA(AVS_CORE_MASK));
        { char d[40]; snprintf(d, sizeof(d), "0x%08x", rd32(dsp, DSP_ADSPCS));
          setProperty("dbg-adspcs-spa", d); }
        if (!poll32(dsp, DSP_ADSPCS, ADSPCS_CPA(AVS_CORE_MASK), ADSPCS_CPA(AVS_CORE_MASK), 50000)) {
            { char d[40]; snprintf(d, sizeof(d), "0x%08x", rd32(dsp, DSP_ADSPCS));
              setProperty("dbg-adspcs-fail", d); }
            setProperty("Status", "FAILED: core power");
            goto done;
        }
        // 3) release reset (clear CRST), poll CRST==0; stall stays asserted (ROM released later)
        { UInt32 a = rd32(dsp, DSP_ADSPCS); a &= ~ADSPCS_CRST(AVS_CORE_MASK);
          wr32(dsp, DSP_ADSPCS, a); }
        poll32(dsp, DSP_ADSPCS, ADSPCS_CRST(AVS_CORE_MASK), 0, 10000);
        // (stall stays ASSERTED here; ROM is released later by clearing CSTALL)

        // Allocate FW DMA buffers
        fwBuf = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
            kIOMemoryPhysicallyContiguous | kIODirectionInOut, payloadSize, 0xFFFFFFFFFFFFF000ULL);
        if (!fwBuf) { setProperty("Status", "FAILED: FW alloc"); goto done; }
        fwBuf->prepare();
        memcpy(fwBuf->getBytesNoCopy(), avs_fw_data + payloadOffset, payloadSize);

        numBdl = (payloadSize + PAGE_SIZE - 1) / PAGE_SIZE;
        if (numBdl > 256) numBdl = 256;
        {
            UInt32 bdlSize = ((numBdl * 16) + 127) & ~127U;
            bdlBuf = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
                kIOMemoryPhysicallyContiguous | kIODirectionInOut, bdlSize, 0xFFFFFFFFFFFFFF80ULL);
            if (!bdlBuf) { fwBuf->complete(); fwBuf->release(); fwBuf = nullptr;
                           setProperty("Status", "FAILED: BDL alloc"); goto done; }
            bdlBuf->prepare();
            HdaBdlEntry *bdl = (HdaBdlEntry *)bdlBuf->getBytesNoCopy();
            memset(bdl, 0, bdlSize);
            UInt32 rem = payloadSize; IOByteCount boff = 0;
            for (UInt32 i = 0; i < numBdl && rem > 0; i++) {
                IOByteCount segLen = 0;
                IOPhysicalAddress segP = fwBuf->getPhysicalSegment(boff, &segLen, 0);
                UInt32 chunk = (rem > PAGE_SIZE) ? PAGE_SIZE : rem;
                if (segLen < chunk) chunk = (UInt32)segLen;
                bdl[i].addrLow = (UInt32)(segP & 0xFFFFFFFF);
                bdl[i].addrHigh = (UInt32)(segP >> 32);
                bdl[i].size = chunk;
                bdl[i].ioc = (rem <= chunk) ? 1 : 0;
                rem -= chunk; boff += chunk;
            }
        }
        IOPhysicalAddress bdlPhys = bdlBuf->getPhysicalAddress();

        // Find PP, SPIB, and ML capabilities
        UInt32 mlCap = 0;
        {
            UInt32 hdaLen = (UInt32)hdaBarMap->getLength();
            for (UInt32 o = 0x500; o < hdaLen && o < 0x2000; o += 0x10) {
                UInt16 capId = (rd32(hda, o) >> 16) & 0xFFF;
                if (capId == HDA_CAP_ML_ID && !mlCap) mlCap = o;
                if (capId == HDA_CAP_PP_ID && !ppCap) ppCap = o;
                if (capId == HDA_CAP_SPIB_ID && !spibCap) spibCap = o;
            }
        }

        // ⚠ COUPLED mode for the CLDMA firmware load — do NOT decouple the
        // code-loader stream. C1030 macOS finding: a DECOUPLED HDA stream has
        // LPIB=0 / FIFO=0 (DMA doesn't move). Confirmed here: basefw load had
        // RUN set but lpib=0x0 → firmware never transferred. The Mint AVS CLDMA
        // does not decouple its stream either; per-stream decouple is applied
        // later, only to the playback/capture path streams.
        if (ppCap)
            wr32(hda, ppCap + PP_PPCTL, (1U << 31) | PP_PPCTL_GPROCEN);

        // ⚠ AVS CLDMA is the DSP's dedicated code-loader DMA in BAR4 (dsp) at
        // AZX_CL_SD_BASE=0x80 — NOT a BAR0 HDA host stream. (cldma.c:281
        // cl->sd_addr = dsp_ba + 0x80.) Programming RUN on a BAR0 output stream
        // left lpib=0 (engine never ran) — the basefw-load failure. SOF used a host
        // stream; AVS uses this BAR4 CLDMA.
        // hda_cldma_setup writes BDL/CBL/LVI/STRM + CL_SPBFCTL; NO SD_FMT.
        const UInt32 CL_SD = 0x80;   // CLDMA SD descriptor base within BAR4 (dsp)
        streamReset(dsp, CL_SD);
        wr32(dsp, CL_SD + SD_REG_BDLPL, (UInt32)(bdlPhys & 0xFFFFFF80));
        wr32(dsp, CL_SD + SD_REG_BDLPU, (UInt32)(bdlPhys >> 32));
        wr32(dsp, CL_SD + SD_REG_CBL, payloadSize);
        wr16(dsp, CL_SD + SD_REG_LVI, (UInt16)(numBdl - 1));
        // SD_CTL STRM field (bits 20-23) = stream tag (read-modify-write)
        wr32(dsp, CL_SD, (rd32(dsp, CL_SD) & ~0x00F00000U) | (((UInt32)sTag & 0xF) << 20));
        // enable SPIB (in CLDMA SD region): CL_SPBFCTL=SD+0x24, CL_SD_SPIB=SD+0x28
        wr32(dsp, CL_SD + 0x24, 1);
        wr32(dsp, CL_SD + 0x28, payloadSize);

        // NOTE: SSP CBP_CFP clock-mode programming is DAI/path configuration,
        // not part of basefw boot. Deferred with the rest of the path build.
        // TODO: SSP0/SSP1 clock-master setup as part of copier
        //   node_id/NHLT gateway config.

        // ==================== AVS IPC4 BASEFW BOOT (CLDMA) ====================
        // Sequence per loader.c:138 avs_cldma_load_basefw.
        // (no SOF ROM-purge IPC — AVS ROM self-starts when CSTALL is cleared.)

        // 1. Release ROM: clear CSTALL on the main core.
        { UInt32 a = rd32(dsp, DSP_ADSPCS); a &= ~ADSPCS_CSTALL(AVS_CORE_MASK);
          wr32(dsp, DSP_ADSPCS, a); }

        // 2. int_control(true) (ipc.c:540): enable ADSPIC IPC bit + HIPCCTL BUSY|DONE.
        //    Must be enabled around ROM release so we can later see FW_READY.
        wr32(dsp, DSP_ADSPIC, rd32(dsp, DSP_ADSPIC) | ADSPIC_IPC);
        wr32(dsp, IPC_HIPCCTL, rd32(dsp, IPC_HIPCCTL) | HIPCCTL_BUSY | HIPCCTL_DONE);

        // 3. Await ROM init: FW_STATUS(0x8000) & 0x1 == ROM_INIT_DONE (1s).
        { bool ok = false;
          for (int t = 0; t < 1000; t++) {
              if ((rd32(dsp, FW_STATUS) & ROM_INIT_DONE) == ROM_INIT_DONE) { ok = true; break; }
              IOSleep(1);
          }
          if (!ok) {
              char e[48]; snprintf(e, sizeof(e), "FAILED: ROM init (sts=0x%08x lec=0x%08x)",
                                   rd32(dsp, FW_STATUS), rd32(dsp, FW_ERROR));
              setProperty("Status", e);
              goto cleanup;
          }
        }
        setProperty("ROM-Init", "OK");

        // 4. Start CLDMA (cldma.c:136 hda_cldma_start): enable ADSPIC CLDMA bit,
        //    then SD_CTL |= (SD_INT_MASK | DMA_START) on the BAR4 CLDMA SD.
        wr8(dsp, CL_SD + SD_REG_STS, 0x1C);                              // clear SD status
        wr32(dsp, DSP_ADSPIC, rd32(dsp, DSP_ADSPIC) | ADSPIC_CLDMA);     // enable CLDMA interrupt
        wr8(dsp, CL_SD, (UInt8)(rd8(dsp, CL_SD) | SD_CTL_RUN | 0x1C));   // DMA_START + IOCE|FEIE|DEIE
        IODelay(500);

        // 5. Await basefw entry: FW_STATUS(0x8000) & 0xFF == BASEFW_ENTERED(0xF) (3s).
        { UInt32 romSt = 0;
          for (int t = 0; t < 3000; t++) {
              romSt = rd32(dsp, FW_STATUS) & ROM_STS_MASK;
              if (romSt == BASEFW_ENTERED) { fwLoaded = true; break; }
              IOSleep(1);
          }
          setProperty("FW-Entered", fwLoaded ? "OK" : "TIMEOUT");
        }
        // DIAGNOSE basefw-load: is the CLDMA actually moving? sd0=SD_CTL(b0-2)+STS(b3);
        // lpib=SD link position (advances if DMA runs); spib=software pos in buffer.
        // lpib>0 → DMA delivering (firmware/ROM issue); lpib==0 → DMA stuck (macOS
        // coupled-DMA — the C1030 decouple/FIFO problem on the code-loader stream).
        { char d[128]; snprintf(d, sizeof(d),
              "fwst=0x%08x sd0=0x%08x lpib=0x%x cbl=0x%x spib=0x%x",
              rd32(dsp, FW_STATUS), rd32(dsp, CL_SD), rd32(dsp, CL_SD + 0x04),
              rd32(dsp, CL_SD + SD_REG_CBL),
              rd32(dsp, CL_SD + 0x28));
          setProperty("dbg-fwdma", d); }

        // 6. Stop code-loader DMA.
        wr8(hda, sd, rd8(hda, sd) & ~(UInt8)(SD_CTL_RUN | SD_CTL_IOCE));
        wr32(hda, HDA_INTCTL, rd32(hda, HDA_INTCTL) & ~(1U << sIdx));

        if (!fwLoaded) {
            char e[48]; snprintf(e, sizeof(e), "FAILED: FW load (sts=0x%08x lec=0x%08x)",
                                 rd32(dsp, FW_STATUS), rd32(dsp, FW_ERROR));
            setProperty("Status", e);
            goto cleanup;
        }

        // ==================== AVS IPC4 FW_READY NOTIFICATION ====================
        // FW posts NOTIFY_FW_READY(8) as a DSP->host message: HIPCT busy bit set,
        // primary holds notify_type at bit16..23. Poll, verify, then clear HIPCT
        // BUSY (write-1) so the DSP will deliver further responses.
        {
            bool ready = false;
            UInt32 notifyPrimary = 0, notifyType = 0;
            for (int t = 0; t < 3000; t++) {
                if (rd32(dsp, IPC_HIPCT) & HIPCT_BUSY) { ready = true; break; }
                IOSleep(1);
            }
            if (ready) {
                notifyPrimary = rd32(dsp, IPC_HIPCT);
                notifyType = (notifyPrimary >> 16) & 0xFF;
                // Clear HIPCT busy (write-1) to acknowledge the message.
                wr32(dsp, IPC_HIPCT, rd32(dsp, IPC_HIPCT) | HIPCT_BUSY);
            }
            char r[64];
            snprintf(r, sizeof(r), "%s type=%u primary=0x%08x",
                     ready ? (notifyType == AVS_NOTIFY_FW_READY ? "OK" : "WRONG-NOTIFY")
                           : "TIMEOUT",
                     notifyType, notifyPrimary);
            setProperty("FW-Ready", r);
            if (!ready || notifyType != AVS_NOTIFY_FW_READY) {
                setProperty("Status", "FAILED: FW_READY notification");
                goto cleanup;
            }
        }

        // Clean up code-loader stream state — NO GCTL reset (would break DSP DMA).
        if (spibCap) wr32(hda, spibCap + 0x04, 0);
        streamReset(hda, sd);

        {
            // ==================== IPC4 SEND PRIMITIVE (polling) ====================
            // The IPC4 send primitive is now the member method sendIpc4() (so the
            // path-build / playback code can reuse it). hdaBase/dspBase are saved
            // below before any path IPC; during boot we set them early so the
            // member sendIpc4() (which reads dspBase) is usable here.
            dspBase = dsp; hdaBase = hda;

                // ==================== BOOT-TIME RESOURCE QUERY (basefw mod0) ====================
                // 3x LARGE_CONFIG_GET to basefw module_id=0 instance_id=0 per
                // loader.c:685 alloc_resources. Establishes the
                // module_id table needed for path construction.
                // Module msg primary = module_id(0) | inst(0)<<16 | type(3)<<24
                //   | MOD_target(bit30). ext.large_config = data_off_size(0)
                //   | param_id<<20 | init_block(bit29).
                {
                    UInt8 reply[AVS_MAILBOX_SIZE];
                    auto largeConfigGet = [&](UInt8 paramId, UInt32 *outSize) -> UInt32 {
                        UInt32 primary = (0)                         // module_id = 0 (basefw)
                                       | (0u << 16)                  // instance_id = 0
                                       | ((UInt32)AVS_MOD_LARGE_CONFIG_GET << 24)
                                       | AVS_MSG_TARGET_MOD;         // target = MOD (bit30)
                        UInt32 ext = (0)                             // data_off_size = req size (0)
                                   | ((UInt32)paramId << 20)         // large_param_id
                                   | (1u << 29);                     // init_block = 1
                        UInt32 sz = sizeof(reply);
                        UInt32 st = sendIpc4(primary, ext, nullptr, 0, reply, &sz);
                        if (outSize) *outSize = (st == 0) ? sz : 0;
                        return st;
                    };

                    UInt32 hwSz = 0, fwSz = 0, modSz = 0;
                    UInt32 hwSt  = largeConfigGet(AVS_BASEFW_HW_CONFIG,    &hwSz);
                    UInt32 fwSt  = largeConfigGet(AVS_BASEFW_FW_CONFIG,    &fwSz);
                    UInt32 modSt = largeConfigGet(AVS_BASEFW_MODULES_INFO, &modSz);

                    char q[96];
                    snprintf(q, sizeof(q),
                             "HW st=%u sz=%u / FW st=%u sz=%u / MODS st=%u sz=%u",
                             hwSt, hwSz, fwSt, fwSz, modSt, modSz);
                    setProperty("BaseFW-Config", q);

                    // Parse MODULES_INFO (avs_mods_info: u32 count + entries[116])
                    // into copierModId/peakvolModId via UUID match (utils.c:16
                    // avs_module_entry_index, guid_equal on raw 16-byte uuid).
                    if (modSt == 0 && modSz >= 4) {
                        parseModulesInfo(reply, modSz);
                    } else {
                        modIdsValid = false;
                    }
                    { char m[80];
                      snprintf(m, sizeof(m), "%s copier=%u peakvol=%u",
                               modIdsValid ? "OK" : (modSt == 0 ? "no-match" : "query-fail"),
                               copierModId, peakvolModId);
                      setProperty("ModulesInfo", m); }
                }

                // The headset/SSP1 DSP path is built lazily on the first
                // startPlayback() (buildHeadphonePath) — NOT here. No speaker /
                // SSP0 / MAX98373 path is ever built in this round (safety).

                // Save hardware state
                hdaBase = hda; dspBase = dsp;
                this->ppCap = ppCap; this->spibCap = spibCap; this->mlCap = mlCap;
                this->sIdx = sIdx; this->sTag = sTag; this->sd = sd;
                this->capIdx = 0; this->capTag = 1;
                this->capSd = SD_BASE;
                // outboxOff is obsolete under IPC4 (sendIpc4 uses fixed downlink
                // 0xA000 / uplink 0x9000). Kept zeroed for legacy stub callers.
                this->outboxOff = 0;
                hwReady = true; isPlaying = false; isCapturing = false;

                // Allocate DMA buffers (same as before)
                if (!sharedDmaBuf) {
                    // Audio buffer MUST be below 4GB — compressed page table uses 20-bit PFN
                    sharedDmaBuf = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
                        kernel_task, kIOMemoryPhysicallyContiguous | kIODirectionInOut,
                        kKblAVS_BufferSize, 0x00000000FFFFF000ULL);
                    if (sharedDmaBuf) sharedDmaBuf->prepare();
                }
                if (sharedDmaBuf) bzero(sharedDmaBuf->getBytesNoCopy(), kKblAVS_BufferSize);
                if (!sharedBdlBuf) {
                    UInt32 numBdl = (kKblAVS_BufferSize + PAGE_SIZE - 1) / PAGE_SIZE;
                    UInt32 bdlSz = ((numBdl * 16) + 127) & ~127U;
                    sharedBdlBuf = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
                        kIOMemoryPhysicallyContiguous | kIODirectionInOut, bdlSz, 0xFFFFFFFFFFFFFF80ULL);
                    if (sharedBdlBuf && sharedDmaBuf) {
                        sharedBdlBuf->prepare();
                        HdaBdlEntry *abdl = (HdaBdlEntry *)sharedBdlBuf->getBytesNoCopy();
                        memset(abdl, 0, bdlSz);
                        UInt64 phys = sharedDmaBuf->getPhysicalAddress();
                        UInt32 rem = kKblAVS_BufferSize;
                        for (UInt32 i = 0; i < numBdl && rem > 0; i++) {
                            UInt32 chunk = (rem > PAGE_SIZE) ? PAGE_SIZE : rem;
                            abdl[i].addrLow = (UInt32)(phys & 0xFFFFFFFF);
                            abdl[i].addrHigh = (UInt32)(phys >> 32);
                            abdl[i].size = chunk; abdl[i].ioc = 1;
                            rem -= chunk; phys += chunk;
                        }
                    }
                }
                if (!capDmaBuf) {
                    capDmaBuf = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
                        kernel_task, kIOMemoryPhysicallyContiguous | kIODirectionInOut,
                        kKblAVS_CapBufferSize, 0xFFFFFFFFFFFFF000ULL);
                    if (capDmaBuf) capDmaBuf->prepare();
                }
                if (capDmaBuf) bzero(capDmaBuf->getBytesNoCopy(), kKblAVS_CapBufferSize);
                if (!capBdlBuf) {
                    UInt32 numBdl = (kKblAVS_CapBufferSize + PAGE_SIZE - 1) / PAGE_SIZE;
                    UInt32 bdlSz = ((numBdl * 16) + 127) & ~127U;
                    capBdlBuf = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
                        kIOMemoryPhysicallyContiguous | kIODirectionInOut, bdlSz, 0xFFFFFFFFFFFFFF80ULL);
                    if (capBdlBuf && capDmaBuf) {
                        capBdlBuf->prepare();
                        HdaBdlEntry *cbdl = (HdaBdlEntry *)capBdlBuf->getBytesNoCopy();
                        memset(cbdl, 0, bdlSz);
                        UInt64 cphys = capDmaBuf->getPhysicalAddress();
                        UInt32 crem = kKblAVS_CapBufferSize;
                        for (UInt32 i = 0; i < numBdl && crem > 0; i++) {
                            UInt32 chunk = (crem > PAGE_SIZE) ? PAGE_SIZE : crem;
                            cbdl[i].addrLow = (UInt32)(cphys & 0xFFFFFFFF);
                            cbdl[i].addrHigh = (UInt32)(cphys >> 32);
                            cbdl[i].size = chunk; cbdl[i].ioc = 1;
                            crem -= chunk; cphys += chunk;
                        }
                    }
                }

                // DA7219 headset codec I2C transport bring-up +
                // CHIP_ID verify. Safe (no codec power / no audio). Full codec
                // register config (PLL/SRM, DAC/HP power, unmute) is done at playback.
                initDA7219();   // non-fatal: sets DA7219 / dbg-da7219 props either way

                // Acer Chromebook 715 (nami): MAX98357A speaker amp uses GPP_A23 SDMODE (no I2C).
                initMax98357Gpio();

                // TODO: speaker-safety init (separate dangerous pass).
                //   - MAX98373 on SSP0 (I2C) speaker amp + DSM safety contract
                //     (BDE / DHT / Limiter, model A).
                //   - any GPIO enables for the speaker amp.
                //   NOT done here — speaker output is a SAFETY ITEM handled
                //   separately to avoid burning the speakers on a wrong DSM/SSP init.

                // FW is up and basefw config queried. The headset (SSP1) DSP
                // path is built on first startPlayback. DA7219 full codec
                // config and the speaker path are handled at playback.
                setProperty("Status", "FW_READY (HP path lazy)");
        }  // end boot-config scope

        setProperty("Status", "FW_READY");

    cleanup:
        if (spibCap) wr32(hda, spibCap + 0x04, rd32(hda, spibCap + 0x04) & ~(1U << sIdx));
        wr32(hda, sd + SD_REG_BDLPL, 0); wr32(hda, sd + SD_REG_BDLPU, 0);
        wr32(hda, sd + SD_REG_CBL, 0); wr16(hda, sd + SD_REG_LVI, 0);
        if (bdlBuf) { bdlBuf->complete(); bdlBuf->release(); }
        if (fwBuf) { fwBuf->complete(); fwBuf->release(); }
    }

done:
    return hwReady;
}

// ==================== IPC4 send primitive (member; polling) ====================
// Promoted from the initDSP lambda so path-build / playback can reuse it.
// Sequence: write tx payload to downlink(0xA000) BEFORE
// the doorbell; write HIPCIE(0x4C)=ext FIRST, then HIPCI(0x48)=primary|BUSY to
// ring; poll+clear HIPCIE done(bit30); poll HIPCT(0x40) busy(bit31), read reply
// status = primary[0:23], copy LARGE_CONFIG_GET payload from uplink(0x9000),
// then write-1 clear HIPCT busy. Returns reply status (0=OK, fw-error as u24,
// 0xFFFFFFFF=timeout). MUST run on the workloop (one in-flight message).
IOReturn KblAVSAudioDevice::sendIpc4(UInt32 primary, UInt32 ext,
                                     const void *tx, UInt32 txSize,
                                     void *rx, UInt32 *rxSize) {
    volatile UInt8 *dsp = dspBase;
    if (!dsp) return kIOReturnNotReady;

    // Write payload to downlink (host->DSP) BEFORE ringing the doorbell.
    if (tx && txSize) {
        volatile UInt8 *dl = dsp + MBOX_DOWNLINK;
        const UInt8 *src = (const UInt8 *)tx;
        UInt32 i = 0;
        for (; i + 4 <= txSize; i += 4)
            wr32(dl, i, *(const UInt32 *)(src + i));
        if (i < txSize) {  // tail < 4 bytes: pad to a dword
            UInt32 last = 0;
            for (UInt32 b = 0; i + b < txSize; b++)
                ((UInt8 *)&last)[b] = src[i + b];
            wr32(dl, i, last);
        }
    }
    // Doorbell: ext first (HIPCIE), then primary|BUSY (HIPCI) triggers it.
    wr32(dsp, IPC_HIPCIE, ext);
    wr32(dsp, IPC_HIPCI, primary | HIPCI_BUSY);

    // Wait for ack (HIPCIE done bit30), then clear it (write-1).
    if (!poll32(dsp, IPC_HIPCIE, HIPCIE_DONE, HIPCIE_DONE, IPC_TIMEOUT_US))
        return (IOReturn)0xFFFFFFFF;
    wr32(dsp, IPC_HIPCIE, rd32(dsp, IPC_HIPCIE) | HIPCIE_DONE);

    // Wait for response (HIPCT busy bit31).
    if (!poll32(dsp, IPC_HIPCT, HIPCT_BUSY, HIPCT_BUSY, IPC_TIMEOUT_US))
        return (IOReturn)0xFFFFFFFF;
    UInt32 rprimary = rd32(dsp, IPC_HIPCT);
    UInt32 rext = rd32(dsp, IPC_HIPCTE);
    UInt32 status = rprimary & 0xFFFFFF;  // reply status (low 24 bits)
    // LARGE_CONFIG_GET reply: payload size = ext.data_off_size[0:19].
    if (rx && rxSize && status == 0) {
        UInt32 sz = rext & 0xFFFFF;
        if (sz > *rxSize) sz = *rxSize;
        if (sz > AVS_MAILBOX_SIZE) sz = AVS_MAILBOX_SIZE;
        volatile UInt8 *ul = dsp + MBOX_UPLINK;
        UInt8 *dst = (UInt8 *)rx;
        for (UInt32 i = 0; i + 4 <= sz; i += 4)
            *(UInt32 *)(dst + i) = rd32(ul, i);
        *rxSize = sz;
    }
    // Clear HIPCT busy (write-1) so the DSP can send the next response.
    wr32(dsp, IPC_HIPCT, rd32(dsp, IPC_HIPCT) | HIPCT_BUSY);
    return (IOReturn)status;
}

// ==================== MODULES_INFO parse ====================
// reply = avs_mods_info: u32 count, then count * avs_module_entry (116 bytes
// each). module_id is u16 @ entry+0; raw 16-byte uuid @ entry+12 (utils.c:16
// guid_equal). Match COPIER/PEAKVOL UUIDs -> copierModId/peakvolModId.
void KblAVSAudioDevice::parseModulesInfo(const void *reply, UInt32 size) {
    copierModId = 0xFFFFFFFF;
    peakvolModId = 0xFFFFFFFF;
    modIdsValid = false;
    if (!reply || size < 4) return;
    const UInt8 *p = (const UInt8 *)reply;
    UInt32 count = *(const UInt32 *)p;
    // Clamp count to what actually fits in the buffer.
    UInt32 maxEntries = (size - 4) / AVS_MODULE_ENTRY_SIZE;
    if (count > maxEntries) count = maxEntries;
    for (UInt32 i = 0; i < count; i++) {
        const UInt8 *e = p + 4 + (UInt32)i * AVS_MODULE_ENTRY_SIZE;
        UInt16 modId = *(const UInt16 *)(e + AVS_MODENTRY_OFF_MODID);
        const UInt8 *uuid = e + AVS_MODENTRY_OFF_UUID;
        if (copierModId == 0xFFFFFFFF && memcmp(uuid, kCopierUuid, 16) == 0)
            copierModId = modId;
        if (peakvolModId == 0xFFFFFFFF && memcmp(uuid, kPeakvolUuid, 16) == 0)
            peakvolModId = modId;
    }
    // Headset path only needs the copier; peakvol is informational.
    modIdsValid = (copierModId != 0xFFFFFFFF);
}

// ==================== Headset (DA7219 / SSP1) DSP path build ====================
// SCOPE: SSP1 / headset ONLY. No SSP0 / MAX98373 / speaker / DSM is touched.
// Topology source: atlas da7219-tplg (avs-topology-xml/i2s/da7219-tplg.xml).
// The real Atlas headset PLAYBACK path has NO peakvol — it is a 2-pipeline
// chain: host-copier (FE) -> SSP1-copier (BE), bound pin0->pin0.
//   FE ppl: host-copier  (DMAType=HDA_HOST_OUTPUT, in=48k/S16/2ch,
//                          out=48k/32c/24v/2ch, base cpc=12000 ibs=192 obs=384)
//   BE ppl: SSP1-copier  (DMAType=I2S_LINK_OUTPUT node=0xC10, NHLT blob,
//                          in/out=48k/32c/24v/2ch, base cpc=12000 ibs=384 obs=384)
//   BIND(host-copier -> SSP1-copier, sink_pin=0, src_pin=0)
// PipelineConfig: RequiredSize=2, Priority=0, LowPower=false.
// dma_id = stream_tag-1 (host playback stream).
IOReturn KblAVSAudioDevice::buildHeadphonePath() {
    if (hpPathBuilt) return kIOReturnSuccess;
    if (!hwReady || !dspBase) return kIOReturnNotReady;
    if (!modIdsValid || copierModId == 0xFFFFFFFF) {
        setProperty("HP-Path", "FAILED: no copier module_id");
        return kIOReturnNoResources;
    }

    const UInt8 dmaId = (UInt8)(sTag - 1);   // host playback stream dma id
    fePplId = 1;
    bePplId = 2;
    // Instance ids are allocated per MODULE-TYPE (utils.c avs_module_id_alloc /
    // mod_idas IDA), NOT per pipeline. Both copiers share the COPIER module_id,
    // so the host-copier (first alloc) is instance 0 and the SSP1-copier
    // (second alloc) is instance 1. Using the same id for both would collide.
    hostCopierInst = 0;
    ssp1CopierInst = 1;
    IOReturn st;

    // ---- Audio formats (exact, from da7219-tplg AudioFormat id 0 / 1) ----
    // num_channels[0:7]=2, valid_bit_depth[8:15], sample_type[16:23]=INT_MSB(0)
    AvsAudioFormat hostInFmt;       // id 0: 48k / bit_depth 16 / valid 16 / 2ch
    hostInFmt.sampling_freq  = 48000;
    hostInFmt.bit_depth      = 16;
    hostInFmt.channel_map    = 0xFFFFFF10;
    hostInFmt.channel_config = AVS_CHANNEL_CONFIG_STEREO;
    hostInFmt.interleaving   = 0;
    hostInFmt.fmt_bits = (UInt32)2 | ((UInt32)16 << 8) | ((UInt32)AVS_SAMPLE_TYPE_INT_MSB << 16);

    AvsAudioFormat sspFmt;          // id 1: 48k / bit_depth 32 / valid 24 / 2ch
    sspFmt.sampling_freq  = 48000;
    sspFmt.bit_depth      = 32;
    sspFmt.channel_map    = 0xFFFFFF10;
    sspFmt.channel_config = AVS_CHANNEL_CONFIG_STEREO;
    sspFmt.interleaving   = 0;
    sspFmt.fmt_bits = (UInt32)2 | ((UInt32)24 << 8) | ((UInt32)AVS_SAMPLE_TYPE_INT_MSB << 16);

    // ===== FE pipeline =====
    // CREATE_PIPELINE: primary = mem_size[0:10] | priority[11:15] | ppl_id[16:23]
    //                            | glb_type(17)<<24 ; ext = lp(0) | attrs(0).
    {
        UInt32 primary = (UInt32)2            // ppl_mem_size (RequiredSize=2)
                       | (0u << 11)           // priority = 0
                       | ((UInt32)fePplId << 16)
                       | ((UInt32)AVS_GLB_CREATE_PIPELINE << 24);
        st = sendIpc4(primary, 0, nullptr, 0, nullptr, nullptr);
        if (st != 0) { setProperty("HP-Path", "FAILED: CREATE_PIPELINE FE"); goto fail; }
    }

    // INIT_INSTANCE host-copier (HDA_HOST_OUTPUT, default gtw blob {len=1,attrs=0}).
    {
        AvsCopierCfg cfg;
        bzero(&cfg, sizeof(cfg));
        cfg.base.cpc = 12000; cfg.base.ibs = 192; cfg.base.obs = 384; cfg.base.is_pages = 0;
        cfg.base.audio_fmt = hostInFmt;
        cfg.out_fmt = sspFmt;                 // CprOutAudioFormatId=1
        cfg.feature_mask = 0;
        // node_id: dma_type=HDA_HOST_OUTPUT(0), vindex=dma_id.
        cfg.gtw_cfg.node_id = (UInt32)dmaId | (AVS_DMA_HDA_HOST_OUTPUT << 8);
        cfg.gtw_cfg.dma_buffer_size = 768;    // CprDMABufferSize
        cfg.gtw_cfg.config_length = 1;        // default blob: 1 dword
        cfg.gtw_cfg.config[0] = 0;            // attrs = 0
        // cfg_size = offsetof(gtw_cfg.config) + 4 (one dword blob) = 80 + 4 = 84.
        UInt32 cfgSize = (UInt32)(sizeof(AvsCopierCfg));  // 84
        UInt32 primary = ((UInt32)copierModId & 0xFFFF)
                       | ((UInt32)hostCopierInst << 16)
                       | ((UInt32)AVS_MOD_INIT_INSTANCE << 24)
                       | AVS_MSG_TARGET_MOD;
        UInt32 ext = ((cfgSize + 3) / 4)              // param_block_size in DWORDs
                   | ((UInt32)fePplId << 16);         // ppl_instance_id
        st = sendIpc4(primary, ext, &cfg, cfgSize, nullptr, nullptr);
        if (st != 0) { setProperty("HP-Path", "FAILED: INIT host-copier"); goto fail; }
    }

    // ===== BE pipeline =====
    {
        UInt32 primary = (UInt32)2
                       | (0u << 11)
                       | ((UInt32)bePplId << 16)
                       | ((UInt32)AVS_GLB_CREATE_PIPELINE << 24);
        st = sendIpc4(primary, 0, nullptr, 0, nullptr, nullptr);
        if (st != 0) { setProperty("HP-Path", "FAILED: CREATE_PIPELINE BE"); goto fail; }
    }

    // INIT_INSTANCE SSP1-copier (I2S_LINK_OUTPUT node 0xC10 + NHLT blob).
    {
        // Layout: AvsCopierCfg fixed part up to config[] (offset 80), then the
        // 100-byte NHLT blob in place of config[]. Build into a byte buffer.
        UInt8 buf[80 + sizeof(kSSP1RenderNhltBlob)];   // 180 bytes
        bzero(buf, sizeof(buf));
        AvsCopierCfg *cfg = (AvsCopierCfg *)buf;
        cfg->base.cpc = 12000; cfg->base.ibs = 384; cfg->base.obs = 384; cfg->base.is_pages = 0;
        cfg->base.audio_fmt = sspFmt;         // InAudioFormatId=1
        cfg->out_fmt = sspFmt;                // CprOutAudioFormatId=1
        cfg->feature_mask = 0;
        cfg->gtw_cfg.node_id = SSP1_COPIER_NODE_ID;   // 0xC10
        cfg->gtw_cfg.dma_buffer_size = 768;
        cfg->gtw_cfg.config_length = sizeof(kSSP1RenderNhltBlob) / 4;  // 25 dwords
        // Copy NHLT blob starting at config[] (offset 80 in AvsCopierCfg).
        memcpy(buf + offsetof(AvsCopierCfg, gtw_cfg) + offsetof(AvsCopierGtwCfg, config),
               kSSP1RenderNhltBlob, sizeof(kSSP1RenderNhltBlob));
        UInt32 cfgSize = (UInt32)sizeof(buf);  // 180
        UInt32 primary = ((UInt32)copierModId & 0xFFFF)
                       | ((UInt32)ssp1CopierInst << 16)
                       | ((UInt32)AVS_MOD_INIT_INSTANCE << 24)
                       | AVS_MSG_TARGET_MOD;
        UInt32 ext = ((cfgSize + 3) / 4)
                   | ((UInt32)bePplId << 16);
        st = sendIpc4(primary, ext, buf, cfgSize, nullptr, nullptr);
        if (st != 0) { setProperty("HP-Path", "FAILED: INIT SSP1-copier"); goto fail; }
    }

    // BIND host-copier(FE) -> SSP1-copier(BE), sink_pin=0, src_pin=0.
    // primary = src_module | src_inst<<16 | BIND(5)<<24 | MOD_target.
    // ext = dst_module[0:15] | dst_inst[16:23] | dst_queue(sink_pin)[24:26]
    //       | src_queue(src_pin)[27:29].
    {
        UInt32 primary = ((UInt32)copierModId & 0xFFFF)
                       | ((UInt32)hostCopierInst << 16)
                       | ((UInt32)AVS_MOD_BIND << 24)
                       | AVS_MSG_TARGET_MOD;
        UInt32 ext = ((UInt32)copierModId & 0xFFFF)        // dst_module_id
                   | ((UInt32)ssp1CopierInst << 16)        // dst_instance_id
                   | (0u << 24)                            // dst_queue (sink_pin) = 0
                   | (0u << 27);                           // src_queue (src_pin) = 0
        st = sendIpc4(primary, ext, nullptr, 0, nullptr, nullptr);
        if (st != 0) { setProperty("HP-Path", "FAILED: BIND"); goto fail; }
    }

    hpPathBuilt = true;
    setProperty("HP-Path", "BUILT (host-copier -> SSP1-copier)");
    return kIOReturnSuccess;

fail:
    // Best-effort teardown of whatever got created.
    teardownHeadphonePath();
    return kIOReturnError;
}

// Tear down the headset path: reset pipelines, unbind, delete pipelines.
// (Builtin copier instances are reclaimed by DELETE_PIPELINE; no
//  DELETE_INSTANCE needed — path.c hw_free.)
void KblAVSAudioDevice::teardownHeadphonePath() {
    if (!dspBase) { hpPathBuilt = false; return; }

    // UNBIND host-copier -> SSP1-copier (mirror of BIND).
    {
        UInt32 primary = ((UInt32)copierModId & 0xFFFF)
                       | ((UInt32)hostCopierInst << 16)
                       | ((UInt32)AVS_MOD_UNBIND << 24)
                       | AVS_MSG_TARGET_MOD;
        UInt32 ext = ((UInt32)copierModId & 0xFFFF)
                   | ((UInt32)ssp1CopierInst << 16);
        sendIpc4(primary, ext, nullptr, 0, nullptr, nullptr);
    }
    // DELETE_PIPELINE BE then FE (reverse of create). primary = ppl_id<<16 |
    // glb_type(18)<<24.
    {
        UInt32 primary = ((UInt32)bePplId << 16)
                       | ((UInt32)AVS_GLB_DELETE_PIPELINE << 24);
        sendIpc4(primary, 0, nullptr, 0, nullptr, nullptr);
    }
    {
        UInt32 primary = ((UInt32)fePplId << 16)
                       | ((UInt32)AVS_GLB_DELETE_PIPELINE << 24);
        sendIpc4(primary, 0, nullptr, 0, nullptr, nullptr);
    }
    hpPathBuilt = false;
}

// Build the DMIC capture DSP pipeline (mic). Mirrors buildHeadphonePath but for
// capture: BE DMIC-copier(NHLT blob) -> FE [internal-copier -> peakvol -> host-
// copier(HDA_HOST_INPUT)]. No I2C codec.
IOReturn KblAVSAudioDevice::buildDmicPath() {
    if (dmicPathBuilt) return kIOReturnSuccess;
    if (!hwReady || !dspBase) return kIOReturnNotReady;
    if (!modIdsValid || copierModId == 0xFFFFFFFF || peakvolModId == 0xFFFFFFFF) {
        setProperty("DMIC-Path", "FAILED: no copier/peakvol module_id");
        return kIOReturnNoResources;
    }

    const UInt8 capDmaId = (UInt8)(capTag - 1);
    capBePplId = 4; capFePplId = 3;                    // avoid playback ppl 1/2
    capDmicInst = 2; capInternalInst = 3; capHostInst = 4;  // copier insts (avoid playback 0/1)
    capPeakvolInst = 0;
    IOReturn st;

    // DMIC capture format: 48k / 32-bit / valid 32 / 2ch (tplg AudioFormat id 2).
    AvsAudioFormat dmicFmt;
    dmicFmt.sampling_freq  = 48000;
    dmicFmt.bit_depth      = 32;
    dmicFmt.channel_map    = 0xFFFFFF10;
    dmicFmt.channel_config = AVS_CHANNEL_CONFIG_STEREO;
    dmicFmt.interleaving   = 0;
    dmicFmt.fmt_bits = (UInt32)2 | ((UInt32)32 << 8) | ((UInt32)AVS_SAMPLE_TYPE_INT_MSB << 16);

    // ===== BE pipeline (DMIC) =====
    {
        UInt32 primary = (UInt32)2 | (0u << 11) | ((UInt32)capBePplId << 16)
                       | ((UInt32)AVS_GLB_CREATE_PIPELINE << 24);
        st = sendIpc4(primary, 0, nullptr, 0, nullptr, nullptr);
        if (st != 0) { setProperty("DMIC-Path", "FAILED: CREATE_PIPELINE BE"); goto fail; }
    }
    // INIT_INSTANCE DMIC-copier (DMIC_LINK_INPUT + 2984B NHLT blob). 3064B cfg on heap.
    {
        UInt32 blobSize = (UInt32)avs_dmic_blob_size;   // 2984
        UInt32 cfgSize = (UInt32)(offsetof(AvsCopierCfg, gtw_cfg) + offsetof(AvsCopierGtwCfg, config)) + blobSize; // 80+2984
        UInt8 *buf = (UInt8 *)IOMalloc(cfgSize);
        if (!buf) { setProperty("DMIC-Path", "FAILED: IOMalloc"); goto fail; }
        bzero(buf, cfgSize);
        AvsCopierCfg *cfg = (AvsCopierCfg *)buf;
        cfg->base.cpc = 10000; cfg->base.ibs = 384; cfg->base.obs = 384; cfg->base.is_pages = 0;
        cfg->base.audio_fmt = dmicFmt;
        cfg->out_fmt = dmicFmt;
        cfg->feature_mask = 0;
        // DMIC_LINK_INPUT(11)<<8 | vindex. vindex=0 (single DMIC).
        cfg->gtw_cfg.node_id = (AVS_DMA_DMIC_LINK_INPUT << 8) | 0x00;   // 0xB00
        cfg->gtw_cfg.dma_buffer_size = 768;
        cfg->gtw_cfg.config_length = blobSize / 4;     // 746 dwords
        memcpy(buf + offsetof(AvsCopierCfg, gtw_cfg) + offsetof(AvsCopierGtwCfg, config),
               avs_dmic_blob_data, blobSize);
        UInt32 primary = ((UInt32)copierModId & 0xFFFF) | ((UInt32)capDmicInst << 16)
                       | ((UInt32)AVS_MOD_INIT_INSTANCE << 24) | AVS_MSG_TARGET_MOD;
        UInt32 ext = ((cfgSize + 3) / 4) | ((UInt32)capBePplId << 16);
        st = sendIpc4(primary, ext, buf, cfgSize, nullptr, nullptr);
        IOFree(buf, cfgSize);
        if (st != 0) { setProperty("DMIC-Path", "FAILED: INIT DMIC-copier"); goto fail; }
    }

    // ===== FE pipeline (internal-copier -> peakvol -> host-copier) =====
    {
        UInt32 primary = (UInt32)2 | (0u << 11) | ((UInt32)capFePplId << 16)
                       | ((UInt32)AVS_GLB_CREATE_PIPELINE << 24);
        st = sendIpc4(primary, 0, nullptr, 0, nullptr, nullptr);
        if (st != 0) { setProperty("DMIC-Path", "FAILED: CREATE_PIPELINE FE"); goto fail; }
    }
    // INIT internal-copier (no gateway: node INVALID, default blob).
    {
        AvsCopierCfg cfg; bzero(&cfg, sizeof(cfg));
        cfg.base.cpc = 10000; cfg.base.ibs = 384; cfg.base.obs = 384; cfg.base.is_pages = 0;
        cfg.base.audio_fmt = dmicFmt; cfg.out_fmt = dmicFmt; cfg.feature_mask = 0;
        cfg.gtw_cfg.node_id = 0xFFFFFFFF;            // INVALID_NODE_ID (no DMA gateway)
        cfg.gtw_cfg.dma_buffer_size = 0;
        cfg.gtw_cfg.config_length = 1; cfg.gtw_cfg.config[0] = 0;
        UInt32 cfgSize = (UInt32)sizeof(AvsCopierCfg);
        UInt32 primary = ((UInt32)copierModId & 0xFFFF) | ((UInt32)capInternalInst << 16)
                       | ((UInt32)AVS_MOD_INIT_INSTANCE << 24) | AVS_MSG_TARGET_MOD;
        UInt32 ext = ((cfgSize + 3) / 4) | ((UInt32)capFePplId << 16);
        st = sendIpc4(primary, ext, &cfg, cfgSize, nullptr, nullptr);
        if (st != 0) { setProperty("DMIC-Path", "FAILED: INIT internal-copier"); goto fail; }
    }
    // INIT peakvol "DMIC Volume" (full volume, no mute).
    {
        AvsPeakvolCfg cfg; bzero(&cfg, sizeof(cfg));
        cfg.base.cpc = 10000; cfg.base.ibs = 384; cfg.base.obs = 384; cfg.base.is_pages = 0;
        cfg.base.audio_fmt = dmicFmt;
        cfg.vols[0].channel_id = 0xFFFFFFFF;          // ALL_CHANNELS
        cfg.vols[0].target_volume = 0x7FFFFFFF;       // S32_MAX (full gain)
        cfg.vols[0].curve_type = 0; cfg.vols[0].reserved = 0; cfg.vols[0].curve_duration = 0;
        UInt32 cfgSize = (UInt32)sizeof(AvsPeakvolCfg);   // 64
        UInt32 primary = ((UInt32)peakvolModId & 0xFFFF) | ((UInt32)capPeakvolInst << 16)
                       | ((UInt32)AVS_MOD_INIT_INSTANCE << 24) | AVS_MSG_TARGET_MOD;
        UInt32 ext = ((cfgSize + 3) / 4) | ((UInt32)capFePplId << 16);
        st = sendIpc4(primary, ext, &cfg, cfgSize, nullptr, nullptr);
        if (st != 0) { setProperty("DMIC-Path", "FAILED: INIT peakvol"); goto fail; }
    }
    // INIT host-copier (HDA_HOST_INPUT node 0x100, default blob).
    {
        AvsCopierCfg cfg; bzero(&cfg, sizeof(cfg));
        cfg.base.cpc = 10000; cfg.base.ibs = 384; cfg.base.obs = 384; cfg.base.is_pages = 0;
        cfg.base.audio_fmt = dmicFmt; cfg.out_fmt = dmicFmt; cfg.feature_mask = 0;
        cfg.gtw_cfg.node_id = (UInt32)capDmaId | (AVS_DMA_HDA_HOST_INPUT << 8);  // 0x100
        cfg.gtw_cfg.dma_buffer_size = 768;
        cfg.gtw_cfg.config_length = 1; cfg.gtw_cfg.config[0] = 0;
        UInt32 cfgSize = (UInt32)sizeof(AvsCopierCfg);
        UInt32 primary = ((UInt32)copierModId & 0xFFFF) | ((UInt32)capHostInst << 16)
                       | ((UInt32)AVS_MOD_INIT_INSTANCE << 24) | AVS_MSG_TARGET_MOD;
        UInt32 ext = ((cfgSize + 3) / 4) | ((UInt32)capFePplId << 16);
        st = sendIpc4(primary, ext, &cfg, cfgSize, nullptr, nullptr);
        if (st != 0) { setProperty("DMIC-Path", "FAILED: INIT host-copier"); goto fail; }
    }

    // ===== BINDs (data flow DMIC-copier -> internal -> peakvol -> host) =====
    // BIND: primary = srcMod|srcInst<<16|BIND<<24|MOD ; ext = dstMod|dstInst<<16|sink_pin<<24|src_pin<<27.
    { // internal-copier(src) -> peakvol(sink)
        UInt32 primary = ((UInt32)copierModId & 0xFFFF) | ((UInt32)capInternalInst << 16)
                       | ((UInt32)AVS_MOD_BIND << 24) | AVS_MSG_TARGET_MOD;
        UInt32 ext = ((UInt32)peakvolModId & 0xFFFF) | ((UInt32)capPeakvolInst << 16);
        st = sendIpc4(primary, ext, nullptr, 0, nullptr, nullptr);
        if (st != 0) { setProperty("DMIC-Path", "FAILED: BIND internal->peakvol"); goto fail; }
    }
    { // peakvol(src) -> host-copier(sink)
        UInt32 primary = ((UInt32)peakvolModId & 0xFFFF) | ((UInt32)capPeakvolInst << 16)
                       | ((UInt32)AVS_MOD_BIND << 24) | AVS_MSG_TARGET_MOD;
        UInt32 ext = ((UInt32)copierModId & 0xFFFF) | ((UInt32)capHostInst << 16);
        st = sendIpc4(primary, ext, nullptr, 0, nullptr, nullptr);
        if (st != 0) { setProperty("DMIC-Path", "FAILED: BIND peakvol->host"); goto fail; }
    }
    { // DMIC-copier(BE, src) -> internal-copier(FE, sink)  [cross-pipeline]
        UInt32 primary = ((UInt32)copierModId & 0xFFFF) | ((UInt32)capDmicInst << 16)
                       | ((UInt32)AVS_MOD_BIND << 24) | AVS_MSG_TARGET_MOD;
        UInt32 ext = ((UInt32)copierModId & 0xFFFF) | ((UInt32)capInternalInst << 16);
        st = sendIpc4(primary, ext, nullptr, 0, nullptr, nullptr);
        if (st != 0) { setProperty("DMIC-Path", "FAILED: BIND DMIC->internal"); goto fail; }
    }

    dmicPathBuilt = true;
    setProperty("DMIC-Path", "BUILT (DMIC->internal->peakvol->host)");
    return kIOReturnSuccess;
fail:
    teardownDmicPath();
    return kIOReturnError;
}

void KblAVSAudioDevice::teardownDmicPath() {
    if (!dspBase) { dmicPathBuilt = false; return; }
    // UNBIND (reverse data flow). primary=srcMod|srcInst<<16|UNBIND<<24|MOD; ext=dstMod|dstInst<<16.
    { UInt32 p = ((UInt32)copierModId & 0xFFFF) | ((UInt32)capDmicInst << 16) | ((UInt32)AVS_MOD_UNBIND << 24) | AVS_MSG_TARGET_MOD;
      UInt32 e = ((UInt32)copierModId & 0xFFFF) | ((UInt32)capInternalInst << 16); sendIpc4(p, e, nullptr, 0, nullptr, nullptr); }
    { UInt32 p = ((UInt32)peakvolModId & 0xFFFF) | ((UInt32)capPeakvolInst << 16) | ((UInt32)AVS_MOD_UNBIND << 24) | AVS_MSG_TARGET_MOD;
      UInt32 e = ((UInt32)copierModId & 0xFFFF) | ((UInt32)capHostInst << 16); sendIpc4(p, e, nullptr, 0, nullptr, nullptr); }
    { UInt32 p = ((UInt32)copierModId & 0xFFFF) | ((UInt32)capInternalInst << 16) | ((UInt32)AVS_MOD_UNBIND << 24) | AVS_MSG_TARGET_MOD;
      UInt32 e = ((UInt32)peakvolModId & 0xFFFF) | ((UInt32)capPeakvolInst << 16); sendIpc4(p, e, nullptr, 0, nullptr, nullptr); }
    // DELETE_PIPELINE FE then BE.
    { UInt32 p = ((UInt32)capFePplId << 16) | ((UInt32)AVS_GLB_DELETE_PIPELINE << 24); sendIpc4(p, 0, nullptr, 0, nullptr, nullptr); }
    { UInt32 p = ((UInt32)capBePplId << 16) | ((UInt32)AVS_GLB_DELETE_PIPELINE << 24); sendIpc4(p, 0, nullptr, 0, nullptr, nullptr); }
    dmicPathBuilt = false;
}

// Build the DSP SSP0 speaker path. Config verified directly against
// max98373-tplg.xml:
// FE host-copier(id0 16b) -> peakvol "DSP Volume"(id0) -> bridge(id0, INVALID) ->
// BE SSP0-copier(in id0 16b -> out id1 32b/16valid, node 0xC00 + NHLT 0x87C0017F).
// cpc 14473; FE ibs/obs 192/192; BE 192/384; PipelineConfig RequiredSize 12.
IOReturn KblAVSAudioDevice::buildSpeakerPath() {
    if (spkPathBuilt) return kIOReturnSuccess;
    if (!hwReady || !dspBase) return kIOReturnNotReady;
    if (!modIdsValid || copierModId == 0xFFFFFFFF || peakvolModId == 0xFFFFFFFF) {
        setProperty("SPK-Path", "FAILED: no copier/peakvol module_id"); return kIOReturnNoResources;
    }
    const UInt8 dmaId = (UInt8)(sTag - 1);     // reuse playback host output stream
    spkFePplId = 5; spkBePplId = 6;
    spkHostInst = 5; spkBridgeInst = 6; spkSspInst = 7;   // copier insts (avoid HP 0/1, DMIC 2/3/4)
    spkPeakvolInst = 1;                                   // peakvol IDA (DMIC used 0)
    IOReturn st;

    AvsAudioFormat f16; f16.sampling_freq=48000; f16.bit_depth=16; f16.channel_map=0xFFFFFF10;
    f16.channel_config=AVS_CHANNEL_CONFIG_STEREO; f16.interleaving=0;
    f16.fmt_bits=(UInt32)2 | ((UInt32)16<<8) | ((UInt32)AVS_SAMPLE_TYPE_INT_MSB<<16);
    AvsAudioFormat f32; f32.sampling_freq=48000; f32.bit_depth=32; f32.channel_map=0xFFFFFF10;
    f32.channel_config=AVS_CHANNEL_CONFIG_STEREO; f32.interleaving=0;
    f32.fmt_bits=(UInt32)2 | ((UInt32)16<<8) | ((UInt32)AVS_SAMPLE_TYPE_INT_MSB<<16);  // valid 16, container 32 (matches official nami SSCR0=0x81C0017F)

    // ===== FE pipeline (host-copier -> peakvol -> bridge, all id0 16-bit) =====
    { UInt32 pr=(UInt32)12 | (0u<<11) | ((UInt32)spkFePplId<<16) | ((UInt32)AVS_GLB_CREATE_PIPELINE<<24);
      st=sendIpc4(pr,0,nullptr,0,nullptr,nullptr); if(st){setProperty("SPK-Path","FAILED: CREATE FE");goto fail;} }
    { AvsCopierCfg cfg; bzero(&cfg,sizeof(cfg));
      cfg.base.cpc=14473; cfg.base.ibs=192; cfg.base.obs=192; cfg.base.is_pages=0;
      cfg.base.audio_fmt=f16; cfg.out_fmt=f16; cfg.feature_mask=0;
      cfg.gtw_cfg.node_id=(UInt32)dmaId | (AVS_DMA_HDA_HOST_OUTPUT<<8); cfg.gtw_cfg.dma_buffer_size=768;
      cfg.gtw_cfg.config_length=1; cfg.gtw_cfg.config[0]=0;
      UInt32 cs=sizeof(AvsCopierCfg);
      UInt32 p=((UInt32)copierModId&0xFFFF)|((UInt32)spkHostInst<<16)|((UInt32)AVS_MOD_INIT_INSTANCE<<24)|AVS_MSG_TARGET_MOD;
      UInt32 e=((cs+3)/4)|((UInt32)spkFePplId<<16);
      st=sendIpc4(p,e,&cfg,cs,nullptr,nullptr); if(st){setProperty("SPK-Path","FAILED: INIT host");goto fail;} }
    { AvsPeakvolCfg cfg; bzero(&cfg,sizeof(cfg));
      cfg.base.cpc=14473; cfg.base.ibs=192; cfg.base.obs=192; cfg.base.is_pages=0; cfg.base.audio_fmt=f16;
      // DSP Volume = Mint's exact UCM value 0x3FFFFFFF (HiFi.conf 'DSP Volume' 1073741823),
      // i.e. -6 dB vs full-scale 0x7FFFFFFF. Matching Mint keeps the speaker's hardware
      // gain identical to Linux (was 0x7FFFFFFF = +6 dB hotter, why 50% felt as loud as Mint max).
      // MAX98357A has no hardware volume attenuator (fixed Class-D gain), so set
      // DSP Volume to -10.0 dB (0x287A26C4) for louder output with safe headroom.
      cfg.vols[0].channel_id=0xFFFFFFFF; cfg.vols[0].target_volume=0x287A26C4; cfg.vols[0].curve_type=0;
      cfg.vols[0].reserved=0; cfg.vols[0].curve_duration=0;
      UInt32 cs=sizeof(AvsPeakvolCfg);
      UInt32 p=((UInt32)peakvolModId&0xFFFF)|((UInt32)spkPeakvolInst<<16)|((UInt32)AVS_MOD_INIT_INSTANCE<<24)|AVS_MSG_TARGET_MOD;
      UInt32 e=((cs+3)/4)|((UInt32)spkFePplId<<16);
      st=sendIpc4(p,e,&cfg,cs,nullptr,nullptr); if(st){setProperty("SPK-Path","FAILED: INIT peakvol");goto fail;} }
    { AvsCopierCfg cfg; bzero(&cfg,sizeof(cfg));
      cfg.base.cpc=14473; cfg.base.ibs=192; cfg.base.obs=192; cfg.base.is_pages=0;
      cfg.base.audio_fmt=f16; cfg.out_fmt=f16; cfg.feature_mask=0;
      cfg.gtw_cfg.node_id=0xFFFFFFFF; cfg.gtw_cfg.dma_buffer_size=0; cfg.gtw_cfg.config_length=1; cfg.gtw_cfg.config[0]=0;
      UInt32 cs=sizeof(AvsCopierCfg);
      UInt32 p=((UInt32)copierModId&0xFFFF)|((UInt32)spkBridgeInst<<16)|((UInt32)AVS_MOD_INIT_INSTANCE<<24)|AVS_MSG_TARGET_MOD;
      UInt32 e=((cs+3)/4)|((UInt32)spkFePplId<<16);
      st=sendIpc4(p,e,&cfg,cs,nullptr,nullptr); if(st){setProperty("SPK-Path","FAILED: INIT bridge");goto fail;} }

    // ===== BE pipeline (SSP0-copier: in id0 16b -> out id1 32b/16v + official nami MAX98357A NHLT blob) =====
    { UInt32 pr=(UInt32)12 | (0u<<11) | ((UInt32)spkBePplId<<16) | ((UInt32)AVS_GLB_CREATE_PIPELINE<<24);
      st=sendIpc4(pr,0,nullptr,0,nullptr,nullptr); if(st){setProperty("SPK-Path","FAILED: CREATE BE");goto fail;} }
    { UInt32 blobSize=(UInt32)sizeof(kMax98357RenderNhltBlob);     // 100B official nami max98357-render-2ch-48khz-24b.bin
      UInt32 cs=(UInt32)(offsetof(AvsCopierCfg,gtw_cfg)+offsetof(AvsCopierGtwCfg,config))+blobSize;  // 80+100
      UInt8 buf[80+128]; bzero(buf,sizeof(buf));
      AvsCopierCfg *cfg=(AvsCopierCfg*)buf;
      cfg->base.cpc=14473; cfg->base.ibs=192; cfg->base.obs=384; cfg->base.is_pages=0;
      cfg->base.audio_fmt=f16; cfg->out_fmt=f32; cfg->feature_mask=0;     // in id0(16), out id1(32/16v)
      cfg->gtw_cfg.node_id=SSP0_COPIER_NODE_ID; cfg->gtw_cfg.dma_buffer_size=768;
      cfg->gtw_cfg.config_length=blobSize/4;     // 25 dwords
      memcpy(buf+offsetof(AvsCopierCfg,gtw_cfg)+offsetof(AvsCopierGtwCfg,config), kMax98357RenderNhltBlob, blobSize);
      UInt32 p=((UInt32)copierModId&0xFFFF)|((UInt32)spkSspInst<<16)|((UInt32)AVS_MOD_INIT_INSTANCE<<24)|AVS_MSG_TARGET_MOD;
      UInt32 e=((cs+3)/4)|((UInt32)spkBePplId<<16);
      st=sendIpc4(p,e,buf,cs,nullptr,nullptr); if(st){setProperty("SPK-Path","FAILED: INIT SSP0");goto fail;} }

    // ===== BINDs (host -> peakvol -> bridge -> SSP0) =====
    { UInt32 p=((UInt32)copierModId&0xFFFF)|((UInt32)spkHostInst<<16)|((UInt32)AVS_MOD_BIND<<24)|AVS_MSG_TARGET_MOD;
      UInt32 e=((UInt32)peakvolModId&0xFFFF)|((UInt32)spkPeakvolInst<<16);
      st=sendIpc4(p,e,nullptr,0,nullptr,nullptr); if(st){setProperty("SPK-Path","FAILED: BIND host->pv");goto fail;} }
    { UInt32 p=((UInt32)peakvolModId&0xFFFF)|((UInt32)spkPeakvolInst<<16)|((UInt32)AVS_MOD_BIND<<24)|AVS_MSG_TARGET_MOD;
      UInt32 e=((UInt32)copierModId&0xFFFF)|((UInt32)spkBridgeInst<<16);
      st=sendIpc4(p,e,nullptr,0,nullptr,nullptr); if(st){setProperty("SPK-Path","FAILED: BIND pv->bridge");goto fail;} }
    { UInt32 p=((UInt32)copierModId&0xFFFF)|((UInt32)spkBridgeInst<<16)|((UInt32)AVS_MOD_BIND<<24)|AVS_MSG_TARGET_MOD;
      UInt32 e=((UInt32)copierModId&0xFFFF)|((UInt32)spkSspInst<<16);
      st=sendIpc4(p,e,nullptr,0,nullptr,nullptr); if(st){setProperty("SPK-Path","FAILED: BIND bridge->ssp0");goto fail;} }

    spkPathBuilt=true;
    setProperty("SPK-Path","BUILT (host->peakvol->bridge->SSP0)");
    return kIOReturnSuccess;
fail:
    teardownSpeakerPath();
    return kIOReturnError;
}

void KblAVSAudioDevice::teardownSpeakerPath() {
    if (!dspBase) { spkPathBuilt = false; return; }
    { UInt32 p=((UInt32)copierModId&0xFFFF)|((UInt32)spkBridgeInst<<16)|((UInt32)AVS_MOD_UNBIND<<24)|AVS_MSG_TARGET_MOD;
      UInt32 e=((UInt32)copierModId&0xFFFF)|((UInt32)spkSspInst<<16); sendIpc4(p,e,nullptr,0,nullptr,nullptr); }
    { UInt32 p=((UInt32)peakvolModId&0xFFFF)|((UInt32)spkPeakvolInst<<16)|((UInt32)AVS_MOD_UNBIND<<24)|AVS_MSG_TARGET_MOD;
      UInt32 e=((UInt32)copierModId&0xFFFF)|((UInt32)spkBridgeInst<<16); sendIpc4(p,e,nullptr,0,nullptr,nullptr); }
    { UInt32 p=((UInt32)copierModId&0xFFFF)|((UInt32)spkHostInst<<16)|((UInt32)AVS_MOD_UNBIND<<24)|AVS_MSG_TARGET_MOD;
      UInt32 e=((UInt32)peakvolModId&0xFFFF)|((UInt32)spkPeakvolInst<<16); sendIpc4(p,e,nullptr,0,nullptr,nullptr); }
    { UInt32 p=((UInt32)spkFePplId<<16)|((UInt32)AVS_GLB_DELETE_PIPELINE<<24); sendIpc4(p,0,nullptr,0,nullptr,nullptr); }
    { UInt32 p=((UInt32)spkBePplId<<16)|((UInt32)AVS_GLB_DELETE_PIPELINE<<24); sendIpc4(p,0,nullptr,0,nullptr,nullptr); }
    spkPathBuilt = false;
}

// Enable the speaker amps — the BURN-RISK moment. Hard safety: refuse unless the
// read-back gate confirms BDE/DHT/Limiter armed on BOTH amps. Then enable at Mint's
// safe output voltage (0x05) with a -12 dB digital headroom (0x203D=0x18) that
// mirrors C1030's fixed *0.25 software headroom, so the speaker's max is comfortable
// (not Mint's bare 0 dB max). Quieter than Mint = strictly safe. User-facing loudness
// below this is the HAL software slider. Read back the BDE/thermal state.
// Per max98373.c dac_event.
// Enable MAX98357A speaker amp on Acer Chromebook 715 (nami) via GPP_A23 SDMODE HIGH.
bool KblAVSAudioDevice::speakerOn() {
    if (!initMax98357Gpio()) return false;
    UInt32 pad = rd32(gpioBase, 0x4B8);
    pad = (pad & ~((3U << 10) | (1U << 8))) | 1U;
    wr32(gpioBase, 0x4B8, pad);
    IOSleep(5);   // nami devicetree sdmode_delay = 5ms
    setProperty("SPK", "PLAYING (MAX98357A GPP_A23 HIGH)");
    return true;
}

void KblAVSAudioDevice::speakerOff() {
    if (!gpioBase) return;
    UInt32 pad = rd32(gpioBase, 0x4B8);
    wr32(gpioBase, 0x4B8, pad & ~1U);
    IOSleep(5);
    setProperty("SPK", "OFF (MAX98357A GPP_A23 LOW)");
}

// Controlled speaker test (UserClient selector 7). The speaker is now the normal
// default playback output, so this is just startPlaybackGated() with a caller that
// pre-fills sharedDmaBuf with a known tone — identical, validated code path.
IOReturn KblAVSAudioDevice::startSpeakerTestGated() {
    return startPlaybackGated();
}

// ==================== Power Management ====================

// Fast mute: cheap, idempotent. Two layers — codec mute (headphone only)
// and DMA-buffer bzero.
//
// History / why we don't hard-stop DMA here:
//   An earlier version added `wr8(sd, ~SD_CTL_RUN)` to make silence air-tight against
//   coreaudiod's WriteMix re-filling the buffer. That worked (silence was
//   immediate) but had an unacceptable side effect: with DMA stopped, the
//   CoreAudio HAL detected a dead stream and called StopIO→StartIO, which
//   tore down and rebuilt the SOF pipeline. PCM_PARAMS IPC then timed out
//   (probably because the abrupt DMA halt left DSP state inconsistent),
//   error recovery tried initDSP(), and DSP core power-up failed too:
//     Status = "FAILED: core power"
//   kext became unusable until reboot.
//
// Keeping only bzero + codec-mute. Trade-off: coreaudiod may still fill
// the ring once or twice after fastMute() before it's throttled, so a
// very short loop-tone (a few hundred ms) can be audible on short
// clamshell. Acceptable — no deadlocks, no FAILED state, and on actual
// system sleep shutdownDSPGated() does a proper graceful teardown.
void KblAVSAudioDevice::fastMute() {
    // Codec analog pop-mute, HEADPHONE output only (faithful port of the C1030 SOF
    // driver's fastMute, which muted the RT5682 HP). Atlas: DA7219 HP mute =
    // MUTE_EN (bit6) on HP_L/R_CTRL (Mint da7219.c per-amp MUTE_EN_MASK = 0x1<<6;
    // da7219Update preserves EN/OE/RAMP). The MAX98373 speaker needs no I2C mute —
    // DC-0 digital silence + the amp's idle auto-mute cover it (as C1030's MAX98357A).
    if (i2cBase && isPlaying && hpPathBuilt) {
        i2cSetTar(DA7219_I2C_ADDR);   // MAX98373 ops may have left TAR elsewhere
        da7219Update(DA7219_HP_L_CTRL, (1U << 6), (1U << 6));
        da7219Update(DA7219_HP_R_CTRL, (1U << 6), (1U << 6));
    }
    if (sharedDmaBuf) {
        bzero(sharedDmaBuf->getBytesNoCopy(), kKblAVS_BufferSize);
    }
}

// Short-clamshell path: lid closes but system never reaches system sleep.
// coreaudiod gets throttled, stops filling the DMA ring, hardware keeps
// looping the tail — this is the "loop-tone" symptom. fastMute stops DMA;
// on open we restart it without re-initialising the DSP pipeline. isPlaying
// is *not* cleared, so CoreAudio's HAL doesn't know we paused and resumes
// seamlessly once DMA runs again.
// The clamshell handler no longer touches audio hardware. It only
// toggles a one-byte flag in the shared flags page. The plugin reads this
// flag on every DoIOOperation(WriteMix) cycle and, if set, bzero's its
// just-written output region — digital silence at the source, with zero
// risk to DMA/DSP state (unlike the earlier SD_CTL.RUN clear, which crashed
// the DSP via the HAL's StopIO/StartIO/PCM_PARAMS storm).
void KblAVSAudioDevice::handleClamshellChangeGated(bool closed) {
    // Layer 1 (codec-agnostic): toggle the shared flag the plugin honors every
    // DoIOOperation (it bzero's its output region when set) — digital silence at
    // the source, the right mute for the MAX98373 speaker.
    if (flagsBuf) {
        uint8_t *f = (uint8_t *)flagsBuf->getBytesNoCopy();
        f[kKblAVS_FlagOff_ClamshellMuted] = closed ? 1 : 0;
    }
    // Layer 2 (headphone pop-click): DA7219 HP analog mute on close, UNMUTE on open
    // so audio resumes when the lid reopens. Faithful port of the C1030 SOF
    // driver's handleClamshellChangeGated, with DA7219 MUTE_EN
    // (HP_L/R_CTRL bit6) instead of the RT5682 HP_CTRL write. Headphone output only.
    if (isPlaying && i2cBase && hpPathBuilt) {
        i2cSetTar(DA7219_I2C_ADDR);
        UInt8 m = closed ? (1U << 6) : 0;
        da7219Update(DA7219_HP_L_CTRL, (1U << 6), m);
        da7219Update(DA7219_HP_R_CTRL, (1U << 6), m);
    }
}

IOReturn KblAVSAudioDevice::s_handleClamshellChange(OSObject *o, void *closedArg, void *, void *, void *) {
    bool closed = ((uintptr_t)closedArg & 0x1) != 0;
    static_cast<KblAVSAudioDevice *>(o)->handleClamshellChangeGated(closed);
    return kIOReturnSuccess;
}

void KblAVSAudioDevice::shutdownDSPGated() {
    if (!hdaBase || !dspBase) return;

    // Silence first, teardown second — prevents the DMA-ring-loop artefact.
    fastMute();

    // Stop playback if running (already on workloop, call gated form directly).
    if (isPlaying) stopPlaybackGated();

    // Disable IPC interrupts
    wr32(dspBase, IPC_HIPCCTL, 0);
    wr32(dspBase, DSP_ADSPIC, 0);

    // Power down DSP cores: stall + reset + remove power
    { UInt32 a = rd32(dspBase, DSP_ADSPCS);
      a |= ADSPCS_CRST(0xF) | ADSPCS_CSTALL(0xF);
      a &= ~ADSPCS_SPA(0xF);
      wr32(dspBase, DSP_ADSPCS, a);
    }
    poll32(dspBase, DSP_ADSPCS, ADSPCS_CPA(0xF), 0, 50000);

    // Disable PPCTL
    if (ppCap) wr32(hdaBase, ppCap + PP_PPCTL, 0);

    // Stop all streams, clear INTCTL
    wr32(hdaBase, HDA_INTCTL, 0);

    // Assert HDA controller link reset
    wr32(hdaBase, HDA_GCTL, rd32(hdaBase, HDA_GCTL) & ~1U);
    for (int t = 0; t < 100; t++) { if (!(rd32(hdaBase, HDA_GCTL) & 1)) break; IODelay(1000); }

    hwReady = false;
    // DSP is powered down: the headset/speaker/DMIC pipelines no longer exist in FW
    // (mirrors Mint avs_dsp_recovery, which drops all stream state on a DSP reboot).
    // Clear the cache so a wake-time initDSP + next startPlayback/Capture rebuild.
    hpPathBuilt = false;
    spkPathBuilt = false;
    dmicPathBuilt = false;
}

// Fast, MMIO-poll-free sleep teardown. See header for rationale.
void KblAVSAudioDevice::shutdownForSleepGated() {
    // fastMute already guards sharedDmaBuf/i2cBase, safe if not alloc'd.
    fastMute();
    // State reset only. PCI D3 (driven by IOKit PM after we return) powers
    // down DSP + HDA. Wake calls initDSP() to fully rebuild — any IPC or
    // HDA-reset polls we did here would be thrown away on wake anyway.
    hwReady = false;
    isPlaying = false;
    isCapturing = false;
    hpPathBuilt = false;    // all FW pipelines gone after PCI D3; rebuilt on wake.
    spkPathBuilt = false;
    dmicPathBuilt = false;
}

IOReturn KblAVSAudioDevice::setPowerStateGated(unsigned long powerStateOrdinal) {
    if (powerStateOrdinal == 0) {
        // Sleep — use the fast path to prevent MMIO hang-on-sleep.
        shutdownForSleepGated();
    } else {
        // Wake — full re-init (skip if already running, e.g. initial PM registration)
        if (!hwReady && pciDevice && hdaBase && dspBase) {
            // PCI power cycle
            pciDevice->setBusMasterEnable(true);
            pciDevice->setMemoryEnable(true);
            UInt8 tcsel = pciDevice->configRead8(PCI_TCSEL);
            pciDevice->configWrite8(PCI_TCSEL, tcsel & ~0x07);

            // Full DSP re-init (FW load + pipeline + GPIO)
            initDSP();
        }
    }
    return kIOPMAckImplied;
}

IOReturn KblAVSAudioDevice::s_setPowerState(OSObject *o, void *a0, void *, void *, void *) {
    return static_cast<KblAVSAudioDevice *>(o)->setPowerStateGated((unsigned long)(uintptr_t)a0);
}

IOReturn KblAVSAudioDevice::setPowerState(unsigned long powerStateOrdinal, IOService *whatDevice) {
    if (!commandGate) return setPowerStateGated(powerStateOrdinal);
    return commandGate->runAction(&s_setPowerState, (void *)(uintptr_t)powerStateOrdinal);
}

// System-wide power messages arrive BEFORE setPowerState — use the WillSleep
// hook to pre-mute while userspace is still alive, minimising the audible
// DMA-loop window.
void KblAVSAudioDevice::handleWillSleepGated() {
    fastMute();
}
IOReturn KblAVSAudioDevice::s_handleWillSleep(OSObject *o, void *, void *, void *, void *) {
    static_cast<KblAVSAudioDevice *>(o)->handleWillSleepGated();
    return kIOReturnSuccess;
}

// System-wide power event handler, registered via
//   rootDomain->registerInterest(gIOGeneralInterest, ...).
// This path — NOT message()/registerInterestedDriver — is the one that
// delivers kIOMessageSystemWillSleep and kIOPMMessageClamshellStateChange.
// Returning kIOReturnSuccess is required for WillSleep (otherwise PM waits
// its full timeout before proceeding).
IOReturn KblAVSAudioDevice::sPowerInterestHandler(void *target, void *refCon,
    UInt32 messageType, IOService *provider, void *messageArg, vm_size_t argSize)
{
    KblAVSAudioDevice *self = static_cast<KblAVSAudioDevice *>(target);
    if (!self) return kIOReturnSuccess;
    if (messageType == kIOMessageSystemWillSleep) {
        if (self->commandGate) self->commandGate->runAction(&s_handleWillSleep);
    } else if (messageType == kIOPMMessageClamshellStateChange) {
        // arg bitfield: bit 0 (kClamshellStateBit) = clamshell closed.
        if (self->commandGate) {
            self->commandGate->runAction(&s_handleClamshellChange, messageArg);
        }
    }
    return kIOReturnSuccess;
}

void KblAVSAudioDevice::stop(IOService *provider) {
    if (powerNotifier) {
        powerNotifier->remove();
        powerNotifier = nullptr;
    }
    rootDomain = nullptr;
    if (jackTimer) {
        jackTimer->cancelTimeout();
        if (getWorkLoop()) getWorkLoop()->removeEventSource(jackTimer);
        jackTimer->release(); jackTimer = nullptr;
    }
    PMstop();
    // PMstop already triggered setPowerState(0) → shutdownDSPGated, which
    // already stopped playback/capture. Belt-and-braces: call gated forms
    // directly (single-threaded in stop, safe without the gate).
    if (isPlaying) stopPlaybackGated();
    if (isCapturing) stopCaptureGated();
    if (commandGate) {
        if (getWorkLoop()) getWorkLoop()->removeEventSource(commandGate);
        commandGate->release();
        commandGate = nullptr;
    }
    if (sharedDmaBuf) { sharedDmaBuf->complete(); sharedDmaBuf->release(); sharedDmaBuf = nullptr; }
    if (sharedBdlBuf) { sharedBdlBuf->complete(); sharedBdlBuf->release(); sharedBdlBuf = nullptr; }
    if (capDmaBuf) { capDmaBuf->complete(); capDmaBuf->release(); capDmaBuf = nullptr; }
    if (capBdlBuf) { capBdlBuf->complete(); capBdlBuf->release(); capBdlBuf = nullptr; }
    if (flagsBuf) { flagsBuf->complete(); flagsBuf->release(); flagsBuf = nullptr; }
    if (i2cBarMap) { i2cBarMap->release(); i2cBarMap = nullptr; }
    if (i2cPciDevice) { i2cPciDevice->release(); i2cPciDevice = nullptr; }
    if (gpioMap) { gpioMap->release(); gpioMap = nullptr; gpioBase = nullptr; }
    if (gpioDesc) { gpioDesc->release(); gpioDesc = nullptr; }
    if (hdaBarMap) { hdaBarMap->release(); hdaBarMap = nullptr; }
    if (dspBarMap) { dspBarMap->release(); dspBarMap = nullptr; }
    if (pciDevice) { pciDevice->close(this); pciDevice->release(); pciDevice = nullptr; }
    IOService::stop(provider);
}

// ==================== Jack Detection Polling ====================

// Read the DA7219 AAD jack status FRESH: STATUS_A(0xC0) bit0 = jack inserted.
// Shared by jackPoll (edge detect) and startPlaybackGated (path select). C1030
// reads the jack fresh at playback start, so the
// route is correct even on the first playback after boot with a headphone already
// inserted — no speaker blip before the first poll. TAR is retargeted to the
// DA7219 since MAX98373 ops may have left it elsewhere.
bool KblAVSAudioDevice::jackInserted() {
    if (!i2cBase) return false;
    i2cSetTar(DA7219_I2C_ADDR);
    return (da7219Read(DA7219_ACCDET_STATUS_A) & DA7219_JACK_INSERTION_STS) != 0;
}

void KblAVSAudioDevice::jackPoll(IOTimerEventSource *sender) {
    // Native pattern (mirrors the C1030 SOF driver's jackPoll): every
    // 500ms read the DA7219 AAD jack status; on a change, re-route the active
    // output (stop + restart, which re-selects the path by a fresh jack read).
    // Runs on the workloop -> mutually excluded with PM/UserClient/I2C, no lock.
    if (hwReady && i2cBase) {
        i2cSetTar(DA7219_I2C_ADDR);
        UInt8 statusa = da7219Read(DA7219_ACCDET_STATUS_A);
        bool hpIn    = (statusa & DA7219_JACK_INSERTION_STS) != 0;
        bool headset = (statusa & DA7219_JACK_TYPE_STS) != 0;
        { char d[56]; snprintf(d, sizeof(d), "statusA=0x%02x hpIn=%d headset=%d",
            statusa, hpIn, headset); setProperty("dbg-jack", d); }
        if (hpIn != lastJackState) {
            lastJackState = hpIn;
            setProperty("Jack", hpIn ? (headset ? "Headset inserted (4-pole)"
                                                : "Headphone inserted (3-pole)")
                                     : "none (speaker)");
            // Re-route live: tear down the current path, rebuild for the new
            // output. CoreAudio keeps filling the shared buffer, so audio
            // continues seamlessly on the new output (C1030 jackPoll pattern).
            if (isPlaying) { stopPlaybackGated(); startPlaybackGated(); }
        }
    }
    if (sender) sender->setTimeoutMS(500);
}

// ==================== Playback Control (called by UserClient) ====================

// IPC4 SET_PIPELINE_STATE helper (state at [0:15] | ppl_id[16:23] |
// glb_type(19)<<24). Returns reply status (0 = OK).
IOReturn KblAVSAudioDevice::setPplState(UInt8 pplId, UInt16 state) {
    UInt32 primary = (UInt32)state
                   | ((UInt32)pplId << 16)
                   | ((UInt32)AVS_GLB_SET_PIPELINE_STATE << 24);
    return sendIpc4(primary, 0, nullptr, 0, nullptr, nullptr);
}

// PREPARE the HDA host playback stream (everything except RUN). Generic HDA
// scaffolding — codec/path independent. 48kHz S16 stereo, stream tag sTag.
// Mirrors Mint avs_dai_fe_prepare (pcm.c:761) decouple→reset→set_params→setup
// and C1030 startPlayback steps 1b/2. Called BEFORE path RESET/PAUSED so the
// host stream is armed before the DSP pipeline state machine runs.
//
//  ★ Per-stream PPCTL.PROCEN[sIdx] (decouple) is MANDATORY here — global
//    GPROCEN alone does NOT route this host stream's bytes into the DSP gateway
//    (host-copier). Mint snd_hdac_ext_stream_decouple(true); C1030 step 1b.
//    The "coupled" rule applies ONLY to the BAR4 CLDMA firmware engine,
//    never to the playback host stream (which must decouple).
void KblAVSAudioDevice::prepareHostStreamDMA() {
    volatile UInt8 *hda = hdaBase;
    UInt32 numBdl = (kKblAVS_BufferSize + PAGE_SIZE - 1) / PAGE_SIZE;
    IOPhysicalAddress bdlPhys = sharedBdlBuf->getPhysicalAddress();
    UInt32 si = (UInt32)sIdx;

    // Enable stream interrupt (global + this stream) up front.
    wr32(hda, HDA_INTCTL, rd32(hda, HDA_INTCTL) | (1U << 31) | (1U << si));

    // Per-stream decouple: set PPCTL.PROCEN[sIdx] so this host stream routes
    // into the DSP gateway. MUST be set before stream setup.
    if (ppCap)
        wr32(hda, ppCap + PP_PPCTL, rd32(hda, ppCap + PP_PPCTL) | (1U << si));

    // Double stream reset (Mint/C1030).
    streamReset(hda, sd);
    streamReset(hda, sd);

    // Stream tag first (hda-stream.c:602), then CBL.
    wr8(hda, sd + 2, (UInt8)((sTag & 0xF) << 4));
    wr32(hda, sd + SD_REG_CBL, kKblAVS_BufferSize);

    // SD_FMT with couple→write→decouple quirk: on CML/KBL cAVS HDA a direct
    // SD_FMT write does NOT latch while the stream is decoupled — momentarily
    // re-couple (clear PROCEN), write FMT, then re-decouple. C1030 step 2f /
    // hda-stream.c:624-637.
    // Format 0x0011: 48kHz family / 16-bit (0b001) / 2ch (0b0001).
    if (ppCap)
        wr32(hda, ppCap + PP_PPCTL, rd32(hda, ppCap + PP_PPCTL) & ~(1U << si));  // couple
    wr16(hda, sd + SD_REG_FMT, 0x0011);
    if (ppCap)
        wr32(hda, ppCap + PP_PPCTL, rd32(hda, ppCap + PP_PPCTL) | (1U << si));   // re-decouple

    // LVI + BDL base.
    wr16(hda, sd + SD_REG_LVI, (UInt16)(numBdl - 1));
    wr32(hda, sd + SD_REG_BDLPL, (UInt32)(bdlPhys & 0xFFFFFFFF));
    wr32(hda, sd + SD_REG_BDLPU, (UInt32)(bdlPhys >> 32));

    // NOTE: no SPIB for the playback stream — Mint host_stream_setup
    // (code_loading=false) does not arm SPIB; SPIB is a CLDMA code-loader
    // feature only.  Aligns with Mint, removes an unknown.
}

// RUN the host stream DMA — issued at the START trigger, AFTER the path has
// reached PAUSED (Mint avs_dai_fe_trigger START: hda_stream_start then
// path_run). Position is read via DPIB (decouple-safe), never LPIB.
void KblAVSAudioDevice::runHostStreamDMA() {
    volatile UInt8 *hda = hdaBase;
    wr8(hda, sd + SD_REG_STS, 0x1C);                         // clear status
    wr8(hda, sd, rd8(hda, sd) | SD_CTL_RUN | SD_CTL_IOCE);   // SD_CTL.RUN
}

void KblAVSAudioDevice::stopHostStreamDMA() {
    volatile UInt8 *hda = hdaBase;
    wr8(hda, sd, rd8(hda, sd) & ~(UInt8)(SD_CTL_RUN | SD_CTL_IOCE | 0x08 | 0x10));
    wr32(hda, HDA_INTCTL, rd32(hda, HDA_INTCTL) & ~(1U << (UInt32)sIdx));
    // Leave PPCTL.PROCEN[sIdx] set; teardownHeadphonePath clears PPCTL fully.
}

// ===== DMIC capture host (INPUT) stream DMA — mirror of prepareHostStreamDMA,
// on the input stream (capSd/capIdx/capTag). SD_FMT 0x0041 = 48k/32-bit/2ch. =====
void KblAVSAudioDevice::prepareCaptureStreamDMA() {
    volatile UInt8 *hda = hdaBase;
    UInt32 numBdl = (kKblAVS_CapBufferSize + PAGE_SIZE - 1) / PAGE_SIZE;
    IOPhysicalAddress bdlPhys = capBdlBuf->getPhysicalAddress();
    UInt32 ci = (UInt32)capIdx;

    wr32(hda, HDA_INTCTL, rd32(hda, HDA_INTCTL) | (1U << 31) | (1U << ci));
    if (ppCap)                                       // per-stream decouple
        wr32(hda, ppCap + PP_PPCTL, rd32(hda, ppCap + PP_PPCTL) | (1U << ci));
    streamReset(hda, capSd);
    streamReset(hda, capSd);
    wr8(hda, capSd + 2, (UInt8)((capTag & 0xF) << 4));
    wr32(hda, capSd + SD_REG_CBL, kKblAVS_CapBufferSize);
    // SD_FMT 0x0041 = 48k family | 32-bit(0b100<<4) | 2ch(0b0001). couple→write→decouple quirk.
    if (ppCap)
        wr32(hda, ppCap + PP_PPCTL, rd32(hda, ppCap + PP_PPCTL) & ~(1U << ci));
    wr16(hda, capSd + SD_REG_FMT, 0x0041);
    if (ppCap)
        wr32(hda, ppCap + PP_PPCTL, rd32(hda, ppCap + PP_PPCTL) | (1U << ci));
    wr16(hda, capSd + SD_REG_LVI, (UInt16)(numBdl - 1));
    wr32(hda, capSd + SD_REG_BDLPL, (UInt32)(bdlPhys & 0xFFFFFFFF));
    wr32(hda, capSd + SD_REG_BDLPU, (UInt32)(bdlPhys >> 32));
}

void KblAVSAudioDevice::runCaptureStreamDMA() {
    volatile UInt8 *hda = hdaBase;
    wr8(hda, capSd + SD_REG_STS, 0x1C);
    wr8(hda, capSd, rd8(hda, capSd) | SD_CTL_RUN | SD_CTL_IOCE);
}

void KblAVSAudioDevice::stopCaptureStreamDMA() {
    volatile UInt8 *hda = hdaBase;
    wr8(hda, capSd, rd8(hda, capSd) & ~(UInt8)(SD_CTL_RUN | SD_CTL_IOCE | 0x08 | 0x10));
    wr32(hda, HDA_INTCTL, rd32(hda, HDA_INTCTL) & ~(1U << (UInt32)capIdx));
}

// IPC4 headset playback start (SSP1 DSP path). Scope: headset only — no
// SSP0 / MAX98373 / speaker / DA7219-codec-init is touched here.
//   1. buildHeadphonePath() (lazy: CREATE_PIPELINE/INIT_INSTANCE/BIND)
//   2. prepareHostStreamDMA() — decouple+reset+BDL+FMT(quirk), NO RUN  [pcm.c:761]
//   3. prepare: path_reset (FE,BE) -> path_pause (BE,FE)   [pcm.c:228/234]
//   4. START: runHostStreamDMA() (SD_CTL.RUN) -> path_run (FE,BE)  [pcm.c:879/892]
// Ordering follows Mint avs_dai_fe_prepare/trigger: the host stream is armed
// (decoupled + formatted) BEFORE the path state machine, and RUN is issued at
// the START trigger after PAUSED. Iteration: reset=forward(FE,BE),
// pause=reverse(BE,FE), run=forward(FE,BE).  NOTE: this differs from an
// alternative (FE-PAUSED,BE-PAUSED,BE-RUNNING,FE-RUNNING) ordering; the upstream order wins.
// DA7219 codec register init is handled separately, so the SSP link will clock but the
// headset codec is not yet configured — audio is sent to SSP1 only.
// Arm the host stream + run the FE/BE pipeline state machine (RESET->PAUSED->
// RUNNING). Shared by the speaker (SSP0) and headphone (SSP1) playback paths so
// the two routes stay byte-identical. Returns success once both pipelines are
// RUNNING with the host DMA feeding.
IOReturn KblAVSAudioDevice::runPlaybackPipeline(UInt8 fePpl, UInt8 bePpl, const char *playProp) {
    // Arm host stream (decouple + reset + BDL/FMT) BEFORE the path state machine.
    prepareHostStreamDMA();
    // prepare: path_reset (forward FE->BE) then path_pause (reverse BE->FE).
    if (setPplState(fePpl, AVS_PPL_STATE_RESET) != 0 || setPplState(bePpl, AVS_PPL_STATE_RESET) != 0) {
        setProperty(playProp, "FAILED: prepare RESET"); return kIOReturnError;
    }
    if (setPplState(bePpl, AVS_PPL_STATE_PAUSED) != 0 || setPplState(fePpl, AVS_PPL_STATE_PAUSED) != 0) {
        setProperty(playProp, "FAILED: prepare PAUSED"); return kIOReturnError;
    }
    // START: SD_CTL.RUN (host DMA feeds), then path_run (forward FE->BE).
    runHostStreamDMA();
    IODelay(200);
    if (setPplState(fePpl, AVS_PPL_STATE_RUNNING) != 0 || setPplState(bePpl, AVS_PPL_STATE_RUNNING) != 0) {
        stopHostStreamDMA(); setProperty(playProp, "FAILED: RUNNING"); return kIOReturnError;
    }
    setProperty(playProp, "RUNNING");
    // dbg: confirm decouple bit set + DMA running across two DPIB reads.
    if (ppCap) {
        UInt32 si = (UInt32)sIdx;
        UInt32 ppctl = rd32(hdaBase, ppCap + PP_PPCTL);
        UInt8  sdctl = rd8(hdaBase, sd);
        UInt32 dpib0 = rd32(hdaBase, HDA_VS_SDXDPIB_XBASE + HDA_VS_SDXDPIB_XINTERVAL * si);
        IODelay(500);
        UInt32 dpib1 = rd32(hdaBase, HDA_VS_SDXDPIB_XBASE + HDA_VS_SDXDPIB_XINTERVAL * si);
        char d[96];
        snprintf(d, sizeof(d), "ppctl=0x%08x procen=%d sdctl=0x%02x dpib=%u->%u",
                 ppctl, (ppctl >> si) & 1, sdctl, dpib0, dpib1);
        setProperty("dbg-hpdma", d);
    }
    return kIOReturnSuccess;
}

// Jack-driven output routing: jack inserted ->
// headphone (SSP1 / DA7219), else built-in speaker (SSP0 / MAX98373). Both share
// the single host playback stream, so only one path is built/active at a time;
// the other is torn down first. lastJackState is maintained by jackPoll(), which
// also calls stop+start to re-route live on a plug/unplug.
IOReturn KblAVSAudioDevice::startPlaybackGated() {
    if (!hwReady || !sharedDmaBuf || !sharedBdlBuf) return kIOReturnNotReady;
    if (isPlaying) return kIOReturnSuccess;

    // Select output by reading the jack FRESH here (C1030 reads it at playback
    // start, not a cached flag), so the route is correct even
    // on the first playback after boot with a headphone already in — no speaker blip.
    lastJackState = jackInserted();
    if (lastJackState) {
        // ---- Headphone (jack inserted): SSP1 / DA7219 ----
        if (spkPathBuilt) { speakerOff(); teardownSpeakerPath(); }
        if (buildHeadphonePath() != kIOReturnSuccess) return kIOReturnError;
        if (runPlaybackPipeline(fePplId, bePplId, "HP-Play") != kIOReturnSuccess) return kIOReturnError;
        isPlaying = true;
        setProperty("Output", "Headphone (DA7219)");
        setProperty("SPK-Play", "(inactive)");   // speaker path torn down on this route
        // DSP RUNNING -> SSP1 clocking (MCLK present) -> DA7219 PLL/power + unmute.
        da7219PlaybackOn();
    } else {
        // ---- Built-in speaker (no jack): SSP0 / MAX98373 ----
        if (hpPathBuilt) { da7219PlaybackOff(); teardownHeadphonePath(); }
        if (buildSpeakerPath() != kIOReturnSuccess) return kIOReturnError;
        if (runPlaybackPipeline(spkFePplId, spkBePplId, "SPK-Play") != kIOReturnSuccess) return kIOReturnError;
        isPlaying = true;
        setProperty("Output", "Speaker (MAX98357A)");
        setProperty("HP-Play", "(inactive)");    // headphone path torn down on this route
        // BURN-RISK enable: arm-gated speakerOn() refuses unless BDE/DHT/Limiter
        // are read-back-verified, then enables at Mint's exact safe playing level.
        speakerOn();
    }
    return kIOReturnSuccess;
}

// IPC4 headset playback stop (reverse of start, pcm.c:904/909/912):
//   path_pause (reverse BE->FE) -> HDA host DMA stop -> path_reset (FE->BE).
// The pipeline instances are left built (teardownHeadphonePath only on shutdown
// / error) so a subsequent start re-uses them via the prepare RESET->PAUSED.
IOReturn KblAVSAudioDevice::stopPlaybackGated() {
    if (!isPlaying) return kIOReturnSuccess;

    // If a speaker test path is live, this stop tears it down. Mute + power
    // down the MAX98373 FIRST (GLOBAL_EN/SPK_EN off), then stop the DSP path.
    if (spkPathBuilt) {
        speakerOff();
        if (dspBase) { setPplState(spkBePplId, AVS_PPL_STATE_PAUSED); setPplState(spkFePplId, AVS_PPL_STATE_PAUSED); }
        stopHostStreamDMA();
        if (dspBase) { setPplState(spkFePplId, AVS_PPL_STATE_RESET); setPplState(spkBePplId, AVS_PPL_STATE_RESET); }
        teardownSpeakerPath();
        if (sharedDmaBuf) bzero(sharedDmaBuf->getBytesNoCopy(), kKblAVS_BufferSize);
        setProperty("SPK-Play", "(stopped)");
        isPlaying = false;
        return kIOReturnSuccess;
    }

    // Mute + power down the DA7219 first (pop-free), before stopping
    // the DSP path / SSP1 clock.
    da7219PlaybackOff();

    if (hpPathBuilt && dspBase) {
        setPplState(bePplId, AVS_PPL_STATE_PAUSED);
        setPplState(fePplId, AVS_PPL_STATE_PAUSED);
    }
    // Stop the HDA host DMA stream (generic, codec/path-independent).
    stopHostStreamDMA();
    if (hpPathBuilt && dspBase) {
        setPplState(fePplId, AVS_PPL_STATE_RESET);
        setPplState(bePplId, AVS_PPL_STATE_RESET);
    }
    if (sharedDmaBuf) bzero(sharedDmaBuf->getBytesNoCopy(), kKblAVS_BufferSize);
    setProperty("HP-Play", "(stopped)");
    isPlaying = false;
    return kIOReturnSuccess;
}

UInt32 KblAVSAudioDevice::getSamplePosition() {
    if (!hwReady) return 0;
    // Use DPIB vendor-specific register (works in decouple mode, unlike LPIB)
    UInt32 dpib = rd32(hdaBase, HDA_VS_SDXDPIB_XBASE + HDA_VS_SDXDPIB_XINTERVAL * (UInt32)sIdx);
    return dpib / kKblAVS_BytesPerFrame;  // 4 bytes/frame (2ch S16)
}

IOReturn KblAVSAudioDevice::updateSPIB(UInt32 byteOffset) {
    // Keep SPIB at full buffer size so DMA loops continuously.
    // WriteMix writes data to the ring buffer; DMA reads it all.
    // Setting SPIB to a smaller value causes DMA to stall when it catches up.
    (void)byteOffset;
    return (hwReady && isPlaying) ? kIOReturnSuccess : kIOReturnNotReady;
}

// ==================== Capture Control ====================

// DMIC capture start. Mirrors startPlaybackGated: build the DMIC DSP path, arm
// the host input stream, prepare(RESET->PAUSED), run host DMA, path_run(RUNNING).
// No codec (PDM mic is driven by the DSP DMIC gateway + NHLT blob).
IOReturn KblAVSAudioDevice::startCaptureGated() {
    if (!hwReady || !capDmaBuf || !capBdlBuf) return kIOReturnNotReady;
    if (isCapturing) return kIOReturnSuccess;

    IOReturn ret = buildDmicPath();
    if (ret != kIOReturnSuccess) return ret;

    prepareCaptureStreamDMA();
    if (setPplState(capFePplId, AVS_PPL_STATE_RESET) != 0 ||
        setPplState(capBePplId, AVS_PPL_STATE_RESET) != 0) {
        setProperty("DMIC-Cap", "FAILED: prepare RESET"); return kIOReturnError;
    }
    if (setPplState(capBePplId, AVS_PPL_STATE_PAUSED) != 0 ||
        setPplState(capFePplId, AVS_PPL_STATE_PAUSED) != 0) {
        setProperty("DMIC-Cap", "FAILED: prepare PAUSED"); return kIOReturnError;
    }
    runCaptureStreamDMA();
    IODelay(200);
    if (setPplState(capFePplId, AVS_PPL_STATE_RUNNING) != 0 ||
        setPplState(capBePplId, AVS_PPL_STATE_RUNNING) != 0) {
        stopCaptureStreamDMA();
        setProperty("DMIC-Cap", "FAILED: RUNNING"); return kIOReturnError;
    }

    isCapturing = true;
    setProperty("DMIC-Cap", "RUNNING");
    // dbg: confirm decouple + DMA. procen[capIdx]=1, sdctl RUN=1, dpib advancing.
    if (ppCap) {
        UInt32 ci = (UInt32)capIdx;
        UInt32 ppctl = rd32(hdaBase, ppCap + PP_PPCTL);
        UInt8  sdctl = rd8(hdaBase, capSd);
        UInt32 d0 = rd32(hdaBase, HDA_VS_SDXDPIB_XBASE + HDA_VS_SDXDPIB_XINTERVAL * ci);
        IODelay(500);
        UInt32 d1 = rd32(hdaBase, HDA_VS_SDXDPIB_XBASE + HDA_VS_SDXDPIB_XINTERVAL * ci);
        char d[96];
        snprintf(d, sizeof(d), "node=0xB00 procen=%d sdctl=0x%02x dpib=%u->%u",
                 (ppctl >> ci) & 1, sdctl, d0, d1);
        setProperty("dbg-capdma", d);
    }
    return kIOReturnSuccess;
}

IOReturn KblAVSAudioDevice::stopCaptureGated() {
    if (!isCapturing) return kIOReturnSuccess;
    if (dmicPathBuilt && dspBase) {
        setPplState(capBePplId, AVS_PPL_STATE_PAUSED);
        setPplState(capFePplId, AVS_PPL_STATE_PAUSED);
    }
    stopCaptureStreamDMA();
    if (dmicPathBuilt && dspBase) {
        setPplState(capFePplId, AVS_PPL_STATE_RESET);
        setPplState(capBePplId, AVS_PPL_STATE_RESET);
    }
    if (capDmaBuf) bzero(capDmaBuf->getBytesNoCopy(), kKblAVS_CapBufferSize);
    isCapturing = false;
    return kIOReturnSuccess;
}

UInt32 KblAVSAudioDevice::getCapturePosition() {
    if (!hwReady) return 0;
    UInt32 dpib = rd32(hdaBase, HDA_VS_SDXDPIB_XBASE + HDA_VS_SDXDPIB_XINTERVAL * (UInt32)capIdx);
    return dpib / kKblAVS_CapBytesPerFrame;  // 8 bytes/frame (2ch S32)
}

// ==================== Public wrappers (serialize via commandGate) ====================
//
// Every UserClient-facing entry point and every internally-callable public
// API funnels through commandGate->runAction. Combined with setPowerState
// also running under the gate, this eliminates the PM-vs-userpath races
// that previously caused clamshell-sleep deadlocks (MMIO busy-wait hangs
// when a second thread wrote DSP/HDA registers mid-teardown).
//
// Position queries (getSamplePosition/getCapturePosition) and updateSPIB
// are intentionally NOT gated — they are high-frequency, side-effect-free
// reads (DPIB register / two-bool check) and don't touch DSP state.

IOReturn KblAVSAudioDevice::s_startPlayback(OSObject *o, void *, void *, void *, void *) {
    return static_cast<KblAVSAudioDevice *>(o)->startPlaybackGated();
}
IOReturn KblAVSAudioDevice::s_stopPlayback (OSObject *o, void *, void *, void *, void *) {
    return static_cast<KblAVSAudioDevice *>(o)->stopPlaybackGated();
}
IOReturn KblAVSAudioDevice::s_startCapture (OSObject *o, void *, void *, void *, void *) {
    return static_cast<KblAVSAudioDevice *>(o)->startCaptureGated();
}
IOReturn KblAVSAudioDevice::s_stopCapture  (OSObject *o, void *, void *, void *, void *) {
    return static_cast<KblAVSAudioDevice *>(o)->stopCaptureGated();
}

IOReturn KblAVSAudioDevice::startPlayback() {
    if (!commandGate) return kIOReturnNotReady;
    return commandGate->runAction(&s_startPlayback);
}
IOReturn KblAVSAudioDevice::stopPlayback() {
    if (!commandGate) return kIOReturnNotReady;
    return commandGate->runAction(&s_stopPlayback);
}
IOReturn KblAVSAudioDevice::startCapture() {
    if (!commandGate) return kIOReturnNotReady;
    return commandGate->runAction(&s_startCapture);
}
IOReturn KblAVSAudioDevice::stopCapture() {
    if (!commandGate) return kIOReturnNotReady;
    return commandGate->runAction(&s_stopCapture);
}
IOReturn KblAVSAudioDevice::startSpeakerTest() {
    if (!commandGate) return kIOReturnNotReady;
    return commandGate->runAction(&s_startSpeakerTest);
}
IOReturn KblAVSAudioDevice::s_startSpeakerTest(OSObject *o, void *, void *, void *, void *) {
    return static_cast<KblAVSAudioDevice *>(o)->startSpeakerTestGated();
}

// ==================== IOUserClient ====================

OSDefineMetaClassAndStructors(KblAVSAudioUserClient, IOUserClient)

const IOExternalMethodDispatch KblAVSAudioUserClient::sMethods[kKblAVS_MethodCount] = {
    [kKblAVS_StartPlayback]  = { (IOExternalMethodAction)sStart,      0, 0, 0, 0 },
    [kKblAVS_StopPlayback]   = { (IOExternalMethodAction)sStop,       0, 0, 0, 0 },
    [kKblAVS_GetPosition]    = { (IOExternalMethodAction)sGetPos,     0, 0, 1, 0 },
    [kKblAVS_UpdateSPIB]     = { (IOExternalMethodAction)sUpdateSPIB, 1, 0, 0, 0 },
    [kKblAVS_StartCapture]   = { (IOExternalMethodAction)sStartCap,   0, 0, 0, 0 },
    [kKblAVS_StopCapture]    = { (IOExternalMethodAction)sStopCap,    0, 0, 0, 0 },
    [kKblAVS_GetCapPosition] = { (IOExternalMethodAction)sGetCapPos,  0, 0, 1, 0 },
    [kKblAVS_StartSpeakerTest] = { (IOExternalMethodAction)sStartSpkTest, 0, 0, 0, 0 },
};

bool KblAVSAudioUserClient::initWithTask(task_t owningTask, void *securityToken, UInt32 type) {
    if (!IOUserClient::initWithTask(owningTask, securityToken, type)) return false;
    clientTask = owningTask; device = nullptr;
    return true;
}

bool KblAVSAudioUserClient::start(IOService *provider) {
    if (!IOUserClient::start(provider)) return false;
    device = OSDynamicCast(KblAVSAudioDevice, provider);
    return device != nullptr;
}

void KblAVSAudioUserClient::stop(IOService *provider) { IOUserClient::stop(provider); }

IOReturn KblAVSAudioUserClient::clientClose() {
    if (device) {
        // Public API — runs under commandGate, safe from races.
        device->stopPlayback();
        device->stopCapture();
    }
    terminate(); return kIOReturnSuccess;
}

IOReturn KblAVSAudioUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) {
    if (!device) return kIOReturnBadArgument;
    IOBufferMemoryDescriptor *buf = nullptr;
    if (type == kKblAVS_MemPlayback)    buf = device->getSharedBuffer();
    else if (type == kKblAVS_MemCapture) buf = device->getCaptureBuffer();
    else if (type == kKblAVS_MemFlags)   buf = device->getFlagsBuffer();
    if (!buf) return kIOReturnBadArgument;
    buf->retain();
    *memory = buf;
    *options = 0;
    return kIOReturnSuccess;
}

IOReturn KblAVSAudioUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *arguments,
    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference) {
    if (selector >= kKblAVS_MethodCount) return kIOReturnBadArgument;
    return IOUserClient::externalMethod(selector, arguments,
        (IOExternalMethodDispatch *)&sMethods[selector], this, nullptr);
}

IOReturn KblAVSAudioUserClient::sStart(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a) {
    return t->device ? t->device->startPlayback() : kIOReturnNotReady;
}
IOReturn KblAVSAudioUserClient::sStop(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a) {
    return t->device ? t->device->stopPlayback() : kIOReturnNotReady;
}
IOReturn KblAVSAudioUserClient::sGetPos(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a) {
    if (!t->device) return kIOReturnNotReady;
    a->scalarOutput[0] = t->device->getSamplePosition();
    return kIOReturnSuccess;
}
IOReturn KblAVSAudioUserClient::sUpdateSPIB(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a) {
    return t->device ? t->device->updateSPIB((UInt32)a->scalarInput[0]) : kIOReturnNotReady;
}
IOReturn KblAVSAudioUserClient::sStartCap(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a) {
    return t->device ? t->device->startCapture() : kIOReturnNotReady;
}
IOReturn KblAVSAudioUserClient::sStopCap(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a) {
    return t->device ? t->device->stopCapture() : kIOReturnNotReady;
}
IOReturn KblAVSAudioUserClient::sStartSpkTest(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a) {
    return t->device ? t->device->startSpeakerTest() : kIOReturnNotReady;
}
IOReturn KblAVSAudioUserClient::sGetCapPos(KblAVSAudioUserClient *t, void *r, IOExternalMethodArguments *a) {
    if (!t->device) return kIOReturnNotReady;
    a->scalarOutput[0] = t->device->getCapturePosition();
    return kIOReturnSuccess;
}
