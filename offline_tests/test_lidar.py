from pathlib import Path
import re,subprocess,tempfile,json,struct
R=Path(__file__).resolve().parents[1] / '源码';A=R/'m400_data_acquisition/application';W=Path(__file__).parent
s=(A/'capture/lidar_capture.c').read_text();fn=re.search(r'static void \*rx_thread\(void \*arg\)\n\{.*?\n\}',s,re.S).group()
source=r'''
#include <dji_camera_manager.h>
#include <dji_mop_channel.h>
#include "core/config.h"
#include "core/capture_io.h"
#include "capture/capture_health.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include <errno.h>
#include <signal.h>
#include <time.h>
#include <sys/resource.h>
#define DAQ_LIDAR_RECV_BUF (512u*1024u)
static DaqConfig cfg;
static int mode,stop,connect_calls,recv_calls,received;
static FILE *g_fp;
static T_DjiMopChannelHandle g_ch;
static uint64_t g_packet_count,g_byte_count;
static unsigned errors[DAQ_E_COUNT];
static const char *context_stage;static uint64_t context_seq;
void daq_event_context(const char *s,uint64_t seq,uint64_t sensor){(void)sensor;context_stage=s;context_seq=seq;}
void daq_event_context_clear(void){context_stage=NULL;}
void daq_event_io_error(DaqEventModule m,DaqEventCode c,uint64_t d,uint64_t o,uint64_t e,uint64_t a){(void)o;(void)e;(void)a;daq_event_error(m,c,d);}

void daq_event_error(DaqEventModule m,DaqEventCode c,uint64_t d){(void)m;(void)d;errors[c]++;
if(c==DAQ_E_MOP_RECV){assert(context_stage&&!strcmp(context_stage,"mop_recv_attempt")&&context_seq==0);}
}
void daq_health_note_receive(DaqHealthChannel c,uint64_t t){(void)c;assert(t==555000);received++;}
const DaqConfig *daq_config_get(void){return &cfg;}
static int lidar_should_stop(void){return stop;}
static uint64_t mono_us(void){if(mode==8){errno=EIO;return 0;}return 555000;}
static void *test_malloc(size_t size){if(mode==6)return NULL;return malloc(size);}
static T_DjiReturnCode test_create(T_DjiMopChannelHandle *ch,E_DjiMopChannelTransType t){(void)t;if(mode==1)return 0xD4;*ch=(T_DjiMopChannelHandle)(uintptr_t)1;return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;}
static T_DjiReturnCode test_connect(T_DjiMopChannelHandle ch,E_DjiChannelAddress a,uint16_t id){(void)ch;(void)a;(void)id;connect_calls++;if(mode==2||(mode==3&&connect_calls>1))return 0xD4;return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;}
static T_DjiReturnCode test_recv(T_DjiMopChannelHandle ch,uint8_t *b,uint32_t cap,uint32_t *len){(void)ch;(void)cap;recv_calls++;if(recv_calls>1){stop=1;*len=0;return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;}if(mode==3)return DJI_ERROR_MOP_CHANNEL_MODULE_CODE_CONNECTION_CLOSE;if(mode==7)return 0xD4;memcpy(b,"abc",3);*len=mode==5?DAQ_LIDAR_RECV_BUF+1:3;return DJI_ERROR_SYSTEM_MODULE_CODE_SUCCESS;}
static int test_sleep(const struct timespec *a,struct timespec *b){(void)a;(void)b;return 0;}
#define DjiMopChannel_Create test_create
#define DjiMopChannel_Connect test_connect
#define DjiMopChannel_RecvData test_recv
#define malloc test_malloc
#define nanosleep test_sleep
'''+fn+r'''
int main(int argc,char **argv){assert(argc==3);mode=atoi(argv[1]);cfg.lidar_mount_pos=1;cfg.lidar_channel_id=49154;cfg.lidar_connect_retry=2;cfg.lidar_connect_wait_ms=0;g_fp=fopen(argv[2],"wb");assert(g_fp);struct rlimit saved;
if(mode==4){signal(SIGXFSZ,SIG_IGN);assert(getrlimit(RLIMIT_FSIZE,&saved)==0);struct rlimit lim=saved;lim.rlim_cur=0;assert(setrlimit(RLIMIT_FSIZE,&lim)==0);}
rx_thread(NULL);
if(mode==4)assert(setrlimit(RLIMIT_FSIZE,&saved)==0);
if(mode==0)assert(g_packet_count==1&&g_byte_count==3&&received==1&&!errors[DAQ_E_THREAD_EXIT]);
if(mode==1)assert(errors[DAQ_E_MOP_CREATE]==1&&errors[DAQ_E_THREAD_EXIT]==1);
if(mode==2)assert(errors[DAQ_E_MOP_CONNECT]==2&&errors[DAQ_E_THREAD_EXIT]==1);
if(mode==3)assert(errors[DAQ_E_MOP_CLOSED]==1&&errors[DAQ_E_MOP_RECONNECT]==1&&errors[DAQ_E_THREAD_EXIT]==1);
if(mode==4)assert(g_packet_count==0&&recv_calls==1&&errors[DAQ_E_THREAD_EXIT]&&(errors[DAQ_E_FLUSH]||errors[DAQ_E_LIDAR_WRITE]));
if(mode==5)assert(errors[DAQ_E_LENGTH]&&errors[DAQ_E_THREAD_EXIT]&&g_packet_count==0);
if(mode==6)assert(errors[DAQ_E_ALLOC]&&errors[DAQ_E_THREAD_EXIT]);
if(mode==7)assert(errors[DAQ_E_MOP_RECV]&&!errors[DAQ_E_THREAD_EXIT]);
if(mode==8)assert(errors[DAQ_E_CLOCK]&&errors[DAQ_E_THREAD_EXIT]&&g_packet_count==0);
daq_file_close(&g_fp,DAQ_EVENT_L3);puts("PASS");return 0;}
'''
# SDK enum name differs by SDK version: use exact declared argument type via header inspection below
source=source.replace('E_DjiMopChannelTransType','E_DjiMopChannelTransType')
with tempfile.TemporaryDirectory(prefix='m400-lidar-branches-') as td:
 t=Path(td);(t/'test.c').write_text(source)
 p=subprocess.run(['clang','-std=gnu99','-Wall','-Wextra','-Werror','-pthread','-fsanitize=address,undefined','-g','-I',str(A),'-I',str(R/'psdk_lib/include'),str(t/'test.c'),str(A/'core/capture_io.c'),'-o',str(t/'test')],text=True,capture_output=True);assert p.returncode==0,p.stderr
 results=[];names=['packet_layout','create_failure','connect_retry_failure','closed_and_reconnect_failure','actual_write_failure','length_overflow','malloc_failure','other_receive_error_then_normal_stop','clock_failure']
 for i,name in enumerate(names):
  p=subprocess.run([str(t/'test'),str(i),str(t/f'{i}.bin')],capture_output=True,text=True);assert p.returncode==0,(name,p.stdout,p.stderr)
  if i==0:assert (t/'0.bin').read_bytes()==struct.pack('<QI',555000,3)+b'abc'
  results.append({'test':name,'exit':p.returncode});print('PASS',name)
(W/'lidar-tests.json').write_text(json.dumps({'groups':9,'results':results,'scope':'extracted rx_thread, SDK calls replaced by controlled stubs; no SDK/hardware execution'},ensure_ascii=False,indent=2))
print('RESULT 9 groups passed; temporary files removed')
