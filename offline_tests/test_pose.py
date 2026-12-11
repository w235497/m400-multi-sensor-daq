from pathlib import Path
import tempfile,subprocess,json,struct,math
R=Path(__file__).resolve().parents[1] / '源码';A=R/'m400_data_acquisition/application';W=Path(__file__).parent
s=(A/'capture/pose_capture.c').read_text().split('int pose_capture_start(const char *out_dir)')[0]
h=r'''
#include <assert.h>
#include <unistd.h>
static void send(double x,double y,float z,unsigned ms){T_DjiFcSubscriptionPositionFused p={0};p.longitude=x/6371008.8;p.latitude=y/6371008.8;p.altitude=z;p.visibleSatelliteNumber=10;T_DjiDataTimestamp t={0};t.millisecond=ms;position_callback((const uint8_t*)&p,sizeof(p),&t);}
int main(int argc,char**argv){assert(argc==3);assert(chdir(argv[2])==0);int mode=atoi(argv[1]);daq_events_reset();assert(daq_log_begin(".")==0);g_q.head=g_q.tail=NULL;g_q.count=0;g_q.stopped=g_q.failed=g_tearing_down=0;daq_timebase_init(&g_tb);g_tb.air_local_n=64;g_tb.air_local_valid=1;g_tb.air_local_offset_us=0;
 if(mode==0){for(int i=0;i<100;i++)send(i*0.06,0,10,1000+i*20);assert(g_q.count==100);}
 if(mode==1){send(5,3,10,1000);send(8,3,10,2000);send(20,3,10,3000);send(199,89,10,4000);assert(g_q.count==4);}
 if(mode==2){send(0,0,10,1000);send(1,0,10,1000);send(2,0,10,900);send(NAN,0,INFINITY,2000);assert(g_q.count==4);}
 if(mode==3){for(int i=0;i<400;i++)send(i%2?1000:0,0,10,1000+20*i);assert(g_q.count==400);}
 /* 即使诊断触发，所有完整位置仍进入原始44字节输出，不加插值或筛点。 */
 g_fp_pose=fopen("pose.bin","wb");assert(g_fp_pose);uint8_t header[64];build_file_header(header);assert(fwrite(header,1,64,g_fp_pose)==64);g_q.stopped=1;writer_thread(NULL);assert(fclose(g_fp_pose)==0);g_fp_pose=NULL;assert(g_q.count==0);int rc=daq_log_end();if(mode!=3)assert(rc==0);assert(!daq_log_session_open());return 0;}
'''
results=[]
with tempfile.TemporaryDirectory(prefix='m400-pose-log-') as td:
 t=Path(td);(t/'test.c').write_text(s+h)
 cmd=['clang','-std=gnu99','-pthread','-fsanitize=address,undefined','-g','-I'+str(R/'psdk_lib/include'),'-I'+str(A),'-I'+str(A/'capture'),str(t/'test.c')]+[str(A/'core'/f) for f in ['timebase.c','config.c','capture_events.c','capture_io.c','capture_log.c']]+[str(A/'capture/capture_health.c'),'-lm','-o',str(t/'test')]
 p=subprocess.run(cmd,capture_output=True,text=True);assert p.returncode==0,p.stderr
 for i,name in enumerate(['normal100_no_log','four_raw_positions_two_jumps','time_backward_and_nonfinite_preserved','400_records_with_399_diagnostics']):
  d=t/name;d.mkdir();p=subprocess.run([str(t/'test'),str(i),str(d)],capture_output=True,text=True,timeout=20);assert p.returncode==0,(name,p.stderr)
  data=(d/'pose.bin').read_bytes();n=[100,4,4,400][i];assert data[:4]==b'DQSD' and len(data)==64+44*n
  records=[struct.unpack_from('<QddffffI',data,64+44*j) for j in range(n)]
  log=(d/'capture.log').read_text() if (d/'capture.log').exists() else ''
  if i==0:assert not log
  if i==1:
   assert log.count('event=POSITION_JUMP ')==2 and 'source_position_seq=3 ' in log and 'distance_m=12.000000' in log
   assert all(r[-1]&1 for r in records)
  if i==2:assert math.isnan(records[3][2]) and math.isinf(records[3][3]) and log.count('event=POSITION_TIME_NONINCREASING ')==2 and 'POSITION_VALUE_INVALID' in log
  if i==3:assert log.count('event=POSITION_JUMP ')==399 # consumer should keep up; tested overflow separately under forced slow sink
  results.append({'name':name,'records':n,'log_rows':len(log.splitlines()),'stderr':p.stderr});print('PASS',name)
(W/'pose-tests.json').write_text(json.dumps(results,ensure_ascii=False,indent=2))
