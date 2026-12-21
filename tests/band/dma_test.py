"""Exercise the sketch's actual nonblocking DMA drain with a fake ADC driver."""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess

base = Path(__file__).resolve().parents[2]
sketch = (base / 'NPG-Lite-EMG-Band/NPG-Lite-EMG-Band.ino').read_text()
source = r'''
#include <cassert>
#include <cstdio>
#include "StreamRows.h"
#define ADC_GET_CHANNEL(p) ((p)->ch)
#define ADC_GET_DATA(p) ((p)->data)
struct adc_digi_output_data_t { uint16_t ch, data; };
constexpr unsigned NUM_CHANNELS_MAX=7, BLOCK_COUNT=20, SOC_ADC_DIGI_RESULT_BYTES=4;
uint8_t NUM_CHANNELS=4, sampleIndex=0;
uint16_t last_vals[7], latestBatteryRaw, batteryWinCount, batteryAvgToSend;
uint32_t have_mask, batteryWinStartMs, batteryWinSum;
const int BATTERY_CHECK_INTERVAL=10000;
int8_t hw2idx[]={0,1,2,-1,-1,-1,3};
using esp_err_t=int;
int adc_handle, battery_cali_handle, ESP_OK=0;
bool batteryCalibrationAvailable=true;
int adc_cali_raw_to_voltage(int,int code,int* mv){*mv=code+100;return 0;}
void sleepWhenLowBattery(){assert(false);}

#define ESP_ERROR_CHECK(x) assert((x)==0)
uint32_t micros(){return 100000;}
int tick=0; int millis(){return tick;}
int fix_raw_if_needed(int n){return n;}
StreamRows<40,13> signalRows;
uint32_t signalEpoch=1, motionEpoch=0, sessionEpoch=0;
StreamRows<128,7> motionRows;
std::atomic<uint32_t> markRequest{0};
StreamEpoch enhancedSubscription, streaming, signalSubscription, motionSubscription;
LossCount submitFailures, adcOverflow, fifoOverflow, blocked;
namespace chords {constexpr unsigned signalHz=500,motionHz=100;}
std::atomic<uint32_t> peerMtu{23}, peerId{0};
unsigned isCharging, lastBatteryPct, lastMotionPoll, credits, calls;
bool motionReady=true, refuse=false, shortWrite=false;
int esp_ble_get_cur_sendable_packets_num(unsigned){return credits;}
void adc_dma_start(){}
void adc_dma_stop(){}
void resetSampleState(){have_mask=0;}
FifoClock motionClock;
std::atomic<bool> advertisedMotion{true};
bool motionRunning=false;
struct FakeImu {
  bool working=true, failStop=false;
  bool detected() {return true;}
  bool ready() {return working;}
  bool configure(bool enable) {
    motionRunning=enable;
    working=enable || !failStop;
    return working;
  }
} imu;
struct Sensor { void fifoEnd(){} void fifoStartRec(){} } IMU;
bool notifyAccepted;
struct BLECharacteristic {
  unsigned len, seq, flags, marks, endSignal, endMotion, handle;
  uint8_t value[271];
  void setValue(const char*){}
  void setValue(uint8_t *p, unsigned n){len=shortWrite ? 0 : n; seq=p[0]; flags=n>=11?p[10]:0;
    assert(n<=sizeof(value)); memcpy(value,p,len);
  }
  unsigned getLength(){return len;}
  unsigned getHandle(){return handle;}
  void submitted(){
    ++calls;
    if(!refuse && len==19 && seq==3 && (flags&32)){
      ++marks; memcpy(&endSignal,value+2,4); memcpy(&endMotion,value+11,4);
    }
  }
  void notify(){submitted(); notifyAccepted=!refuse;}
} enhancedChar, *pEnhanced=&enhancedChar, signalChar, motionChar, *pDataCharacteristic=&signalChar, *pIMUCharacteristic=&motionChar;
#if defined(CONFIG_NIMBLE_ENABLED)
bool failAllocation=false;
int os_msys_num_free(){return credits;}
struct os_mbuf {const void* data; unsigned length;} mbuf;
os_mbuf* ble_hs_mbuf_from_flat(const void* data, unsigned length){
  mbuf={data,length}; return failAllocation ? nullptr : &mbuf;
}
int ble_gatts_notify_custom(unsigned id,unsigned handle,os_mbuf* packet){
  assert(id==peerId && handle<3 && packet==&mbuf);
  BLECharacteristic* targets[]={&signalChar,&motionChar,&enhancedChar};
  auto* c=targets[handle];
  assert(packet->length==c->len && !memcmp(packet->data,c->value,c->len));
  c->submitted(); return refuse ? 1 : 0;
}
#endif
unsigned cursor=0, remaining=0;
int adc_continuous_read(int, uint8_t* buf, unsigned maxLen, uint32_t* len, int) {
  while(remaining && *len + 4 <= maxLen){
    unsigned slot=cursor%4;
    adc_digi_output_data_t value{uint16_t(slot==3 ? 6 : slot), uint16_t(cursor/4)};
    memcpy(buf+*len, &value, 4);
    ++cursor; --remaining; *len+=4;
  }
  return 0;
}
'''
source += sketch[sketch.index('void radioStats('):sketch.index('BLECharacteristic *pDataCharacteristic;')]
source += sketch[sketch.index('static bool configureMotion(bool active) {'):sketch.index('// The sensor still samples')]
source += sketch[sketch.index('static uint32_t scanTime;'):sketch.index('void loop() {')]
source += sketch[sketch.rindex('static void handle_adc_dma_and_notify() {'):]
source += r'''
int main() {
  signalChar.handle=0; motionChar.handle=1; enhancedChar.handle=2;
  remaining=35*4-1;
  handle_adc_dma_and_notify();
  assert(signalRows.size()==34 && have_mask==7);
  remaining=35*4+1;
  handle_adc_dma_and_notify();
  assert(!remaining && !have_mask && signalRows.size()==40 && signalRows.dropped==30);
  assert(sampleIndex==10 && batteryWinCount==3 && batteryWinSum==119+139+159);
  puts("DMA split-read, mid-read overflow and battery cadence passed");
  streaming.set(true);
  signalSubscription.set(true);
  motionSubscription.set(true);
  syncSession();
  assert(!signalRows.size());
  remaining=40*4;
  handle_adc_dma_and_notify();
  for (int i=0; i<10; ++i) motionRows.push(last_vals,3);
  pumpStreams();
  assert(!calls && !submitFailures); // zero credits
  credits=1;
  refuse=true;
  pumpStreams();
  assert(calls==1 && submitFailures==1 && signalRows.size()==40 && motionRows.size()==10);
  refuse=false;
  pumpStreams();
  assert(calls==5 && signalRows.size()==36 && motionRows.size()==6);
  assert(signalChar.seq==2 && motionChar.seq==2); // no accepted retry
  streaming.set(false);
  streaming.set(true);
  pumpStreams();
  assert(calls==5);
  syncSession();
  assert(!signalRows.size() && !motionRows.size());
  remaining=20*4;
  handle_adc_dma_and_notify();
  signalSubscription.set(false);
  signalSubscription.set(true);
  pumpStreams();
  syncSession();
  assert(calls==5 && !signalRows.size());
  adcOverflow.increment();
  fifoOverflow.increment();
  uint16_t a,m,f,o;
  radioStats(a,m,f,o);
  assert(a==30 && !m && f==1 && o==2);
  for(unsigned i=0; i<65536; ++i) fifoOverflow.increment();
  radioStats(a,m,f,o);
  assert(o==65535);
  fifoOverflow.n.store(0); // isolate the next test session
  puts("credit, rejection, fairness, epoch and radioStats checks passed");
  remaining=20*4;
  handle_adc_dma_and_notify();
  shortWrite=true;
  pumpStreams();
  assert(calls==5 && signalRows.size()==20 && submitFailures==2);
  shortWrite=false;
  pumpStreams();
  assert(signalChar.seq==6 && signalRows.size()==12);
  puts("short characteristic write retained");
  enhancedSubscription.set(true); streaming.set(true,44); peerMtu=247; syncSession();
  remaining=20*4; handle_adc_dma_and_notify();
  refuse=true; pumpStreams(); assert(signalRows.size()==20 && enhancedChar.seq==3);
  refuse=false; pumpStreams(); assert(!signalRows.size() && enhancedChar.seq==1);
  puts("enhanced START status retry before data passed");
  radioStats(a,m,f,o);
  assert(a==30 && !m && !signalRows.dropped);
  puts("START2 preserves lifetime drop counters");
  remaining=3*4; handle_adc_dma_and_notify(); motionRows.push(last_vals,3);
  tick=10; markRequest=streaming.snapshot(); pumpStreams();
  assert(!signalRows.size() && !motionRows.size() && enhancedChar.seq==3 && enhancedChar.flags==32);
  puts("partial data batches drain before recording checkpoint");
  streaming.set(true,55); syncSession(); remaining=20*4;handle_adc_dma_and_notify(); remaining=20*4;handle_adc_dma_and_notify();
  auto check=[](uint8_t* b,unsigned){static uint32_t t; uint32_t now;memcpy(&now,b+6,4);if(t)assert(now-t==40000);t=now;return true;};
  for(int i=0;i<2;i++)assert(signalRows.send(247,20,check,0,0,55,1)==Tx::Accepted);
  puts("DMA backlog preserved 40ms between batches");
  pumpStreams(); adcOverflow.increment();tick+=1100; pumpStreams();
  assert(enhancedChar.seq==3 && (enhancedChar.flags&4));
  markRequest=streaming.snapshot(); pumpStreams();
  assert(enhancedChar.seq==3 && enhancedChar.flags==36);
  puts("unknown hardware overflow survives periodic status until MARK");
  tick+=1100; pumpStreams(); assert(enhancedChar.flags==4);
  puts("lost marker cannot clear uncertainty within the same session");
  streaming.set(true,56); syncSession(); pumpStreams();
  const auto beforeMarks=enhancedChar.marks;
  remaining=23*4; handle_adc_dma_and_notify(); motionRows.push(last_vals,3);
  credits=0; markRequest=streaming.snapshot(); pumpStreams();
  // A stalled link must not move the cut as both producers keep sampling.
  remaining=4*4; handle_adc_dma_and_notify(); motionRows.push(last_vals,3);
  credits=1; refuse=true; pumpStreams(); refuse=false;
  for(int i=0;i<5 && enhancedChar.marks==beforeMarks;++i){tick+=40;pumpStreams();}
  assert(enhancedChar.marks==beforeMarks+1 && enhancedChar.endSignal==23 && enhancedChar.endMotion==1);
  assert(signalRows.size()==4 && motionRows.size()==1);
  puts("MARK freezes both totals through zero credits, rejection and new acquisition");
  tick+=100; fifoOverflow.n.store(65535); markRequest=streaming.snapshot();pumpStreams();
  fifoOverflow.increment(); markRequest=streaming.snapshot();pumpStreams();
  assert(enhancedChar.flags==36);
  puts("saturated loss counters fail closed on subsequent MARK");
  streaming.set(false);
  advertisedMotion=false; // INFO read before the idle retry sees the fault.
  syncSession(); // Simulated successful idle FIFO recovery.
  streaming.set(true,57); syncSession(); assert(!motionRunning);
  streaming.set(false); syncSession();
  advertisedMotion=true; // A fresh idle INFO now allows XYZ.
  streaming.set(true,58); syncSession(); assert(motionRunning);
  puts("idle recovery cannot add an unadvertised XYZ stream");
  fifoOverflow.n.store(0);
  imu.failStop=true; streaming.set(false);syncSession();imu.failStop=false;
  streaming.set(true,59);syncSession();pumpStreams();assert(enhancedChar.flags==20);
  markRequest=streaming.snapshot();pumpStreams();assert(enhancedChar.flags==36);
  streaming.set(false);syncSession();advertisedMotion=false;
  streaming.set(true,60);syncSession();pumpStreams();assert(enhancedChar.flags==16 && !motionRunning);
  puts("failed FIFO stop marks next advertised motion start and MARK, not signal-only sessions");
  imu.failStop=true; streaming.set(false);syncSession();
  streaming.set(true,61);syncSession();pumpStreams();assert(enhancedChar.flags==16);
  markRequest=streaming.snapshot();pumpStreams();assert(enhancedChar.flags==32);
#if defined(CONFIG_NIMBLE_ENABLED)
  streaming.set(true,62);syncSession();
  remaining=20*4;handle_adc_dma_and_notify();
  const auto beforeCalls=calls, beforeFailures=unsigned(submitFailures);
  failAllocation=true; pumpStreams();
  assert(calls==beforeCalls && submitFailures==beforeFailures+1 && signalRows.size()==20);
  failAllocation=false; pumpStreams();
  assert(calls==beforeCalls+2 && !signalRows.size());
  puts("NimBLE allocation failure retains pending START and data for retry");
#endif
}
'''
with TemporaryDirectory() as folder:
    binary = Path(folder) / 'dma'
    for stack in ('CONFIG_BLUEDROID_ENABLED', 'CONFIG_NIMBLE_ENABLED'):
        subprocess.run(['c++','-std=c++17','-fsanitize=address,undefined','-D'+stack,'-I',str(base/'NPG-Lite-EMG-Band'),
                        '-x','c++','-','-o',str(binary)],input=source,text=True,check=True)
        subprocess.run([binary],check=True)
