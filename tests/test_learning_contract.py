"""Exercise the real learning handlers with fake peripheral and display boundaries."""
from pathlib import Path
import subprocess
import tempfile

root=Path(__file__).resolve().parents[1]
m=(root/'firmware/BUSA_1M_WIFI_3v_GOOGLE/BUSA_Main.h').read_text()
u=(root/'firmware/BUSA_Display_N4R8/BUSA_TouchUI.h').read_text()
def extract(src, start, end):
    return src[src.index(start):src.index(end,src.index(start))]

start=extract(m,'void startKeyLearning(){','\n}\n')+'\n}\n'
next_handler=extract(m,'static void busaApi_keypadNext(BusaLocalRequest& server){','static void busaApi_keypadUndo(')
queue=extract(u,'            if(page_==5&&sub_==6&&diagnosticTab_>=0&&!waiting_&&diagQueuedAction_','            if(page_==5&&sub_==6&&diagnosticTab_>=0&&!waiting_&&!displaySleeping_')
# Only extract real production functions; no reimplementation of the handlers.
harness=r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
using String=std::string;
bool keypadLearning=false, keyHeld=false, tftDirty=false;
uint8_t learnStep=0, newPairs[20]={};
int pendingPair=-1,candidatePair=-1,previousMainPage=0,approvedSettingsItem=0,currentPage=0,diagModule=0,tftView=0;
uint8_t candidateStep=255;
uint32_t candidateAt=0,pendingAt=0,clockMs=200;
String keypadMessage;
int resetCalls=0,commitCalls=0,committed=-1;
bool commitOk=true;
uint32_t millis(){return clockMs;}
bool elapsed(uint32_t now,uint32_t then,uint32_t interval){return uint32_t(now-then)>=interval;}
void busaKeyScanReset(){++resetCalls;}
int scanKeyPair(){assert(false && "API handler must not own the sliced scanner");return -3;}
bool learnCommitPair(int p){++commitCalls;committed=p;return commitOk;}
struct BusaLocalRequest {
  int code=0;String body;bool authorized=true;
  bool local()const{return authorized;}
  String arg(const char*)const{return "YES";}
  void send(int c,const char*,const String& b){code=c;body=b;}
};
'''+start+next_handler+r'''
struct Display {
  int page_=5,sub_=6,diagnosticTab_=1,diagQueuedAction_=0,last=0,calls=0;
  bool waiting_=false;
  struct Session{bool live=true;bool connected(){return live;}}session_;
  void action(int id){last=id;++calls;}
  void tick(){
'''+queue+r'''
  }
};
int main(){
  startKeyLearning();
  assert(keypadLearning&&learnStep==0&&resetCalls==1);
  learnStep=3;newPairs[0]=0x12;candidatePair=0x34;candidateStep=3;candidateAt=clockMs;
  startKeyLearning();
  assert(learnStep==3&&newPairs[0]==0x12&&candidatePair==0x34&&resetCalls==1);
  BusaLocalRequest r;
  busaApi_keypadNext(r);
  assert(r.code==200&&commitCalls==1&&committed==0x34);
  candidateStep=2;busaApi_keypadNext(r);assert(r.code==409&&commitCalls==1);
  candidateStep=3;clockMs=10200;busaApi_keypadNext(r);assert(r.code==409&&commitCalls==1);
  candidateAt=clockMs;commitOk=false;busaApi_keypadNext(r);assert(r.code==409&&commitCalls==2);
  r.authorized=false;busaApi_keypadNext(r);assert(r.code==403&&commitCalls==2);
  for(int id:{217,218,219,220,433,434}){
    Display d;d.diagQueuedAction_=id;d.waiting_=true;d.tick();assert(d.calls==0&&d.diagQueuedAction_==id);
    d.waiting_=false;d.tick();assert(d.calls==1&&d.last==id&&d.diagQueuedAction_==0);
    d.tick();assert(d.calls==1);
  }
  Display d;d.diagQueuedAction_=433;d.session_.live=false;d.tick();assert(d.calls==0);
}
'''
with tempfile.TemporaryDirectory() as td:
    src=Path(td)/'learning.cpp'
    exe=Path(td)/'learning'
    src.write_text(harness)
    subprocess.run(['g++','-std=c++11','-Wall','-Wextra','-Werror',str(src),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('PASS: repeat start preserves keyboard training, manual Next uses a complete candidate, queued learning actions run once independent of a diagnostic reply')
