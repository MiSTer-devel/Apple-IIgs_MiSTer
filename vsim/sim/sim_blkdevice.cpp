#include <cstdint>
#include <cstring>
#include <iostream>
#include <queue>
#include <string>

#include "sim_blkdevice.h"
#include "sim_console.h"
#include "verilated.h"

#ifndef _MSC_VER
#else
#define WIN32
#endif


static DebugConsole console;

IData* sd_lba[kVDNUM]= {NULL,NULL,NULL,NULL,NULL,
                   NULL,NULL,NULL,NULL,NULL};
SData* sd_rd=NULL;
SData* sd_wr=NULL;
SData* sd_ack=NULL;
SData* sd_buff_addr=NULL;
CData* sd_buff_dout=NULL;
CData* sd_buff_din[kVDNUM]= {NULL,NULL,NULL,NULL,NULL,
                   NULL,NULL,NULL,NULL,NULL};
CData* sd_buff_wr=NULL;
SData* img_mounted=NULL;
CData* img_readonly=NULL;
QData* img_size=NULL;


#define bitset(byte,nbit)   ((byte) |=  (1<<(nbit)))
#define bitclear(byte,nbit) ((byte) &= ~(1<<(nbit)))
#define bitflip(byte,nbit)  ((byte) ^=  (1<<(nbit)))
#define bitcheck(byte,nbit) ((byte) &   (1<<(nbit)))


void SimBlockDevice::MountDisk( std::string file, int index) {
	bool was_mounted = disk[index].is_open();
	// Close existing disk if already mounted
	if (was_mounted) {
		printf("BLKDEV: Closing existing disk %d before re-mount\n", index);
		disk[index].close();
	}
	bool ro = false;
	disk[index].open(file.c_str(), std::ios::out | std::ios::in | std::ios::binary | std::ios::ate);
	if (!disk[index]) {
		disk[index].clear();
		disk[index].open(file.c_str(), std::ios::in | std::ios::binary | std::ios::ate);
		if (disk[index]) ro = true;
	}
        if (disk[index]) {
           int64_t new_size = (int64_t)disk[index].tellg();
           disk[index].seekg(0);
           // Store basename for UI display
           std::string basename = file;
           size_t slash = file.find_last_of("/\\");
           if (slash != std::string::npos)
               basename = file.substr(slash + 1);
           disk_name[index] = basename;
           printf("BLKDEV: disk %d inserted (%s) size=%lld bytes%s\n", index, file.c_str(), (long long)new_size, ro ? " [RO]" : "");
           if (index == 0) {
               // NIB floppy format check: 232960 = 35 tracks × 6656 bytes/track
               if (new_size == 232960) {
                   printf("BLKDEV: Detected 5.25\" NIB format (35 tracks × 6656 bytes)\n");
               } else {
                   printf("BLKDEV: WARNING - Floppy size %lld doesn't match expected NIB size 232960\n", (long long)new_size);
               }
           }
           // MiSTer behavior: single mount pulse with new size, whether fresh or swap
           // For swap, Verilog side handles the rescan via 1-cycle glitch on woz_ctrl_mount
           disk_size[index] = new_size;
           readonly[index] = ro;
           mountQueue[index] = 1;
           header_size[index] = 0;
           if (was_mounted)
               printf("BLKDEV: Disk swap for drive %d (single pulse, size=%lld)\n", index, (long long)new_size);
           else
               printf("BLKDEV: Fresh mount for drive %d (size=%lld)\n", index, (long long)new_size);
        }else {
		fprintf(stderr,"BLKDEV ERROR: Failed to open: %s\n",file.c_str());
	}

}

void SimBlockDevice::EjectDisk(int index) {
	if (disk[index].is_open()) {
		disk[index].close();
	}
	disk_size[index] = 0;
	mountQueue[index] = 1;  // Triggers mount pulse with size=0, Verilog sees unmount
	disk_name[index].clear();
	printf("BLKDEV: disk %d ejected\n", index);
}

bool SimBlockDevice::IsMounted(int index) {
	return disk[index].is_open();
}


void SimBlockDevice::BeforeEval(int cycles)
{
//
// switch to a new disk if current_disk is -1
// check to see if we need a read or a write or a mount
//

// wait until the computer boots to start mounting, etc
 if (cycles<2000) return;

 for (int i=0; i<kVDNUM;i++)
 {

//fprintf(stderr,"current_disk = %d *sd_rd %x ack_delay %x reading %d writing %d\n",current_disk,*sd_rd,ack_delay,reading,writing);

    if (current_disk == i) {
    // send data
    if (ack_delay==1) {
      if (reading && (*sd_buff_wr==0) &&  (bytecnt<xfer_len)) {
         *sd_buff_dout = disk[i].get();
         *sd_buff_addr = bytecnt++;
         *sd_buff_wr= 1;
         //printf("cycles %x reading %X : %X ack %x\n",cycles,*sd_buff_addr,*sd_buff_dout,*sd_ack );
      } else if(writing && *sd_buff_addr != bytecnt && (*sd_buff_addr< kBLKSZ)) {
      //} else if(writing && (bytecnt < kBLKSZ)) {
        if (i == 5 && bytecnt < 8)
            printf("WOZ_SAVE_DMA[%d]: addr=%d bytecnt=%d data=%02X\n", i, *sd_buff_addr, bytecnt, *(sd_buff_din[i]));
        disk[i].put(*(sd_buff_din[i]));
        *sd_buff_addr = bytecnt;
      } else {
	  *sd_buff_wr=0;

	  if (writing) {
		  if (bytecnt>=kBLKSZ) {
			  writing=0;
			  if (i == 4 || i == 5) {
			      printf("WOZ_DMA[%d]: Block write complete (bytecnt=%d)\n", i, bytecnt);
			      disk[i].flush();  // Ensure data reaches disk (survives kill)
			  }
		  }
		  if (bytecnt<kBLKSZ)
		  	bytecnt++;
	  }
	  else if (reading) {
        	if(bytecnt == xfer_len) {
         	 	reading = 0;
        	} 
        }
      }
    } else {
	  *sd_buff_wr=0;
    } 
    }

    // issue a mount if we aren't doing anything, and the img_mounted has no bits set
    if (!reading && !writing && mountQueue[i] && !*img_mounted) {
            // 2IMG/.2mg parse: read the 64-byte header if the "2IMG" magic is present
            // and use its data_offset/data_length fields directly. This correctly
            // handles images with trailing comment or creator chunks after the data.
            // Layout (all little-endian): bytes 0-3 magic, 8-9 header length (=64),
            // 24-27 data_offset, 28-31 data_length.
            if (disk_size[i] >= 64) {
                    unsigned char hdr[64];
                    disk[i].seekg(0);
                    disk[i].read((char *)hdr, 64);
                    if (disk[i] && !memcmp(hdr, "2IMG", 4)) {
                            uint16_t hdr_len    = (uint16_t)hdr[8]  | ((uint16_t)hdr[9]  << 8);
                            uint32_t data_off   = (uint32_t)hdr[24] | ((uint32_t)hdr[25] << 8)
                                                | ((uint32_t)hdr[26] << 16) | ((uint32_t)hdr[27] << 24);
                            uint32_t data_len   = (uint32_t)hdr[28] | ((uint32_t)hdr[29] << 8)
                                                | ((uint32_t)hdr[30] << 16) | ((uint32_t)hdr[31] << 24);
                            uint32_t block_cnt  = (uint32_t)hdr[20] | ((uint32_t)hdr[21] << 8)
                                                | ((uint32_t)hdr[22] << 16) | ((uint32_t)hdr[23] << 24);
                            uint64_t data_len64 = data_len;
                            if (data_len64 == 0) data_len64 = (uint64_t)block_cnt * kBLKSZ;
                            if (hdr_len != 64 || data_off < 64 ||
                                (int64_t)(data_off + data_len64) > disk_size[i]) {
                                    fprintf(stderr, "2IMG header looks malformed (hdr_len=%u "
                                                    "data_off=%u data_len=%llu file=%lld); "
                                                    "skipping header adjustment\n",
                                                    hdr_len, data_off, (unsigned long long)data_len64,
                                                    (long long)disk_size[i]);
                            } else {
                                    // 2MG lock bit (flags bit 31, hdr[15] bit 7) also marks image read-only
                                    if (hdr[15] & 0x80) readonly[i] = true;
                                    fprintf(stderr, "Detected \"2IMG\" (data_off=%u data_len=%llu%s)\n",
                                                    data_off, (unsigned long long)data_len64,
                                                    readonly[i] ? " [LOCKED]" : "");
                                    header_size[i] = data_off;
                                    disk_size[i]   = (int64_t)data_len64;
                            }
                    }
            }
           printf("BLKDEV: Mounting drive %d, img_size=%lld, header_offset=%lld, ro=%d\n",
                  i, (long long)disk_size[i], (long long)header_size[i], readonly[i] ? 1 : 0);
           if (i == 0) {
               printf("FLOPPY: Mount signal sent - setting img_mounted[0], expecting floppy_track to detect mount\n");
           }
           mountQueue[i]=0;
           *img_size = (QData)disk_size[i];
	   *img_readonly = readonly[i] ? 1 : 0;
           disk[i].seekg(header_size[i]);
           bitset(*img_mounted,i);
           ack_delay=1200;
    } else if (ack_delay==1 && bitcheck(*img_mounted,i)) {
           // Clear mount flag after ack_delay expires - allows next queued mount to proceed
           // Verilog side latches state on rising edge (WOZ) or level (HDD), so pulse is sufficient
           printf("BLKDEV: Mount flag cleared for drive %d\n", i);
        bitclear(*img_mounted,i) ;
    } else { if (!reading && !writing && ack_delay>0) ack_delay--; }

    // start reading when sd_rd pulses high
    if ((current_disk==-1 || current_disk==i) && (bitcheck(*sd_rd,i) || bitcheck(*sd_wr,i) )) {
       // set current disk here..
       current_disk=i;
      if (!ack_delay) {
        uint32_t lba = *(sd_lba[i]);
        int64_t seek_off = (int64_t)lba * kBLKSZ + header_size[i];
        xfer_len = kBLKSZ;
        if (bitcheck(*sd_rd,i)) {
        	reading = true;
        	// SD_SINGLE_BLOCK_REPLY=1 models MiSTer Main's IIgs disk layer
        	// (support/a2/iigs_disk.cpp iigs_read), which answers every request
        	// with exactly one block whatever sd_blk_cnt asks for.
        	static int single_reply = -1;
        	if (single_reply < 0) { const char* e = getenv("SD_SINGLE_BLOCK_REPLY"); single_reply = (e && atoi(e)) ? 1 : 0; }
        	if (sd_blk_cnt[i] && !single_reply) xfer_len = (*(sd_blk_cnt[i]) + 1) * kBLKSZ;
	}
        if (bitcheck(*sd_wr,i)) {
        	writing = true;
	}

        disk[i].clear();
        if (writing) {
            disk[i].seekp(seek_off);
        } else {
            disk[i].seekg(seek_off);
        }
        // Debug output for floppy (index 0) - show track calculation
        if (i == 0) {
            uint32_t track = lba / 13;  // 13 sectors per track
            uint32_t sector = lba % 13;
            printf("FLOPPY DMA: LBA=%u (track=%u sector=%u) seek=%06llX reading=%d writing=%d\n",
                   lba, track, sector, (unsigned long long)seek_off, reading, writing);
        }
        if (i == 4 || i == 5) {
            printf("WOZ_DMA[%d]: LBA=%u seek=0x%06llX %s\n",
                   i, lba, (unsigned long long)seek_off,
                   writing ? "WRITE" : "READ");
        }
        bytecnt = 0;
        *sd_buff_addr = 0;
        // WOZ drives (index 4=5.25", index 5=3.5") use minimal ack_delay for instant track loading
        // This simulates having all track data pre-cached in memory
        // Using 2 cycles minimum to allow the protocol handshake to work
        // WOZ_ACK_DELAY (env) models realistic HW SD track-load latency for WOZ drives,
        // so a half-track re-seek's reload takes real time (as on silicon) instead of being
        // instant. Used to investigate copy-protection timing (see
        // doc/loderunner-woz-hw-bisect-handoff.md). Default 2 keeps regression fast/identical.
        static int woz_ack = -1;
        if (woz_ack < 0) { const char* e = getenv("WOZ_ACK_DELAY"); woz_ack = e ? atoi(e) : 2; }
        ack_delay = (i == 4 || i == 5) ? woz_ack : 1200;
      }
    }

    if (current_disk == i) {
      if (ack_delay==1) {
           bitset(*sd_ack,i);
	   //printf("setting sd_ack: %x\n",*sd_ack);
      } else {
           bitclear(*sd_ack,i);
	   //printf("clearing sd_ack: %x\n",*sd_ack);
      }
      if((ack_delay > 1) || ((ack_delay == 1) && !reading && !writing))
        ack_delay--;
      if (ack_delay==0 && !reading && !writing) 
	current_disk=-1;
    }
  }
}

void SimBlockDevice::AfterEval()
{
}


SimBlockDevice::SimBlockDevice(DebugConsole c) {
	console = c;
        current_disk=-1;

        sd_rd = NULL;
        sd_wr = NULL;
        sd_ack = NULL;
        sd_buff_addr = NULL;
        sd_buff_dout = NULL;
	for (int i=0;i<kVDNUM;i++) {
           sd_lba[i] = NULL;
           sd_blk_cnt[i] = NULL;
	   sd_buff_din[i] = NULL;
           mountQueue[i]=0;
           disk_size[i]=0;
           header_size[i]=0;
           readonly[i]=false;
        }
        sd_buff_wr=NULL;
        img_mounted=NULL;
        img_readonly=NULL;
        img_size=NULL;
}

SimBlockDevice::~SimBlockDevice() {

}
