.section __DATA,__avs_fw
.globl _avs_fw_data
.globl _avs_fw_size
_avs_fw_data:
.incbin "KblAVSAudio/Firmware/dsp_basefw.bin"
_avs_fw_data_end:

.section __DATA,__avs_fwsz
_avs_fw_size:
.quad _avs_fw_data_end - _avs_fw_data

// DMIC capture NHLT gateway blob (2ch/48k/32-bit variant, nhlt.dat offset 0xC40,
// md5 872307ec…). 2984 bytes. Goes into the DMIC-copier gtw_cfg.
.section __DATA,__avs_dmic
.globl _avs_dmic_blob_data
.globl _avs_dmic_blob_size
_avs_dmic_blob_data:
.incbin "KblAVSAudio/Firmware/dmic_blob.bin"
_avs_dmic_blob_data_end:

.section __DATA,__avs_dmicsz
_avs_dmic_blob_size:
.quad _avs_dmic_blob_data_end - _avs_dmic_blob_data

// SSP0 speaker render NHLT gateway blob (100 bytes, SSCR0=0x87C0017F S16,
// nhlt.dat). Goes into the SSP0-copier gtw_cfg (config_length=25 dwords).
.section __DATA,__avs_ssp0
.globl _avs_ssp0_blob_data
.globl _avs_ssp0_blob_size
_avs_ssp0_blob_data:
.incbin "KblAVSAudio/Firmware/ssp0_blob.bin"
_avs_ssp0_blob_data_end:

.section __DATA,__avs_ssp0sz
_avs_ssp0_blob_size:
.quad _avs_ssp0_blob_data_end - _avs_ssp0_blob_data
