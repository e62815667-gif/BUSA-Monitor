"""Execute retired BLE policy, historical recovery and unchanged OTA boot policy.
All SDK and NVS calls are mocks. No ESP32, phone, cloud or Flash is contacted.
"""
from pathlib import Path
import os,re,subprocess,tempfile

ROOT=Path(__file__).resolve().parents[1]
SKETCH=ROOT/'firmware/BUSA_1M_WIFI_3v_GOOGLE'
MAIN=(SKETCH/'BUSA_Main.h').read_text()
RAIN=(SKETCH/'BUSA_RainMaker.h').read_text()


def function(source, signature):
    start=source.index(signature);first=source.index('{',start);depth=1;pos=first+1
    while depth:
        if source[pos]=='{':depth+=1
        elif source[pos]=='}':depth-=1
        pos+=1
    return source[start:pos]


def run_cpp(code, name):
    with tempfile.TemporaryDirectory() as directory:
        source=Path(directory)/(name+'.cpp');binary=Path(directory)/name
        source.write_text(code)
        subprocess.run(['g++','-std=c++11','-Wall','-Wextra','-Werror','-I'+str(SKETCH),str(source),'-o',str(binary)],check=True)
        subprocess.run([str(binary)],check=True)


COMMON=r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
#include <map>
#include <atomic>
class String:public std::string{public:using std::string::string;String(const std::string&s):std::string(s){}bool isEmpty()const{return empty();}};
using esp_err_t=int;const int ESP_OK=0,ESP_FAIL=-1,ESP_ERR_NOT_FOUND=1,ESP_ERR_INVALID_STATE=2,ESP_ERR_NOT_SUPPORTED=3;
'''

run_cpp(COMMON+r'''
#include "BUSA_BleBootRecovery.h"
int main(){
 BusaBleBootRecovery s;auto a=s.tick(100,100,true,false,false);assert(!a.restart&&!a.stop);
 // Even after a successful credential event, waiting until PROV_END is mandatory.
 a=s.tick(9000,100,false,false,false);assert(!a.restart&&!a.stop);
 a=s.tick(20000,100,false,true,false);assert(!a.restart);
 assert(!s.tick(23999,100,false,true,false).restart);
 assert(s.tick(24000,100,false,true,false).restart);
 BusaBleBootRecovery noadv;
 assert(!noadv.tick(29999,0,false,false,false).stop);
 assert(noadv.tick(30000,0,false,false,false).stop);
 assert(!noadv.tick(30001,0,false,false,false).stop);
 assert(!noadv.tick(45000,0,false,false,false).restart&&noadv.stopTimeout);
 assert(noadv.tick(49000,0,false,false,false).restart);
 BusaBleBootRecovery timeout;timeout.tick(1,0,true,false,false);
 assert(timeout.tick(180000,0,false,false,false).stop);
 timeout.tick(181000,0,false,true,false);assert(timeout.tick(185000,0,false,true,false).restart);
 BusaBleBootRecovery failed;assert(!failed.tick(0,0,false,false,true).restart);
 assert(failed.tick(4000,0,false,false,true).restart);
 BusaBleBootRecovery wrap;uint32_t begin=UINT32_MAX-1000;
 assert(!wrap.tick(begin,begin,true,false,false).restart);
 wrap.tick(begin+2000,begin,false,true,false);
 assert(wrap.tick(begin+6000,begin,false,true,false).restart);
}
''','recovery')

run_cpp(COMMON+r'''
struct esp_partition_t{const char*label;uint32_t address;};
enum esp_ota_img_states_t{ESP_OTA_IMG_UNDEFINED,ESP_OTA_IMG_PENDING_VERIFY,ESP_OTA_IMG_VALID,ESP_OTA_IMG_INVALID};
esp_partition_t current={"ota_0",0x10000},next={"ota_1",0x310000};
const esp_partition_t* running=&current;const esp_partition_t* boot=&next;
esp_ota_img_states_t imageState=ESP_OTA_IMG_PENDING_VERIFY;
int queryRc=ESP_OK,markRc=ESP_OK,marks=0;
const esp_partition_t* esp_ota_get_running_partition(){return running;}
const esp_partition_t* esp_ota_get_boot_partition(){return boot;}
int esp_ota_get_state_partition(const esp_partition_t*,esp_ota_img_states_t* out){*out=imageState;return queryRc;}
int esp_ota_mark_app_valid_cancel_rollback(){++marks;if(markRc==ESP_OK)imageState=ESP_OTA_IMG_VALID;return markRc;}
// Deliberately NO esp_ota_set_boot_partition API: compiling a reselection is an error.
struct SerialMock{void printf(const char*,...){}}Serial0;
int busaOtaConfirmResult=ESP_ERR_NOT_FOUND;
String busaOtaRunning,busaOtaBoot;
#include "BUSA_OtaBoot.h"
int main(){
 assert(busaOtaPendingVerification());busaConfirmRunningImage(false);
 assert(marks==0&&busaOtaPendingVerification()&&busaOtaConfirmResult==ESP_ERR_INVALID_STATE);
 busaConfirmRunningImage(true);assert(marks==1&&!busaOtaPendingVerification());
 assert(busaOtaConfirmResult==ESP_OK&&boot==&next);
 busaConfirmRunningImage(true);assert(marks==1&&boot==&next);
 imageState=ESP_OTA_IMG_PENDING_VERIFY;markRc=ESP_FAIL;busaConfirmRunningImage(true);
 assert(marks==2&&busaOtaPendingVerification()&&busaOtaConfirmResult==ESP_FAIL&&boot==&next);
 queryRc=ESP_ERR_NOT_FOUND;busaConfirmRunningImage(true);assert(marks==2&&boot==&next);
 queryRc=ESP_FAIL;busaConfirmRunningImage(true);assert(marks==2&&busaOtaConfirmResult==ESP_FAIL);
 running=nullptr;busaConfirmRunningImage(true);assert(busaOtaConfirmResult==ESP_ERR_NOT_FOUND&&marks==2);
}
''','ota_boot')

# Production API and NVS migration are tested with mock transport/storage.
# No radio or provisioning API is provided: any attempted reactivation fails to compile.
policy_stub=COMMON+r'''
struct Prefs {
 bool pending=true; int writes=0;
 bool getBool(const char* key,bool fallback){assert(!strcmp(key,"rmPairNext"));return pending?true:fallback;}
 size_t putBool(const char* key,bool value){assert(!strcmp(key,"rmPairNext")&&!value);++writes;pending=value;return 1;}
 String getString(const char* key,const char* fallback){assert(!strcmp(key,"rmStage"));return fallback;}
}prefs;
bool busaNvsReady=true,busaRmStarted=false;
const char* busaRmService="PROV_TEST";
String quoteJson(const String& v){return String("\"")+v+"\"";}
String busaRainMakerTelemetryJSON(){return "{}";}
struct BusaLocalRequest{
 bool isLocal=true;String confirmation="YES";int status=0;String body;bool noStore=false;
 bool local(){return isLocal;}String arg(const char* key){assert(!strcmp(key,"confirm"));return confirmation;}
 void send(int code,const char* mime,const String& payload){assert(!strcmp(mime,"application/json"));status=code;body=payload;}
 void sendHeader(const char* key,const char* value){assert(!strcmp(key,"Cache-Control")&&!strcmp(value,"no-store"));noStore=true;}
};
'''
run_cpp(policy_stub+'\n'+'\n'.join(function(MAIN,sig) for sig in (
 'static void busaCancelRetiredBleRequest()', 'static void busaApi_rainmakerEnable(',
 'static void busaApi_rainmakerDisable(', 'static void busaApi_rainmakerStatus('))+r'''
int main(){
 busaNvsReady=false;busaCancelRetiredBleRequest();assert(prefs.pending&&prefs.writes==0);
 busaNvsReady=true;busaCancelRetiredBleRequest();assert(!prefs.pending&&prefs.writes==1);
 busaCancelRetiredBleRequest();assert(!prefs.pending&&prefs.writes==1);
 BusaLocalRequest request;
 for(bool cloud:{false,true}){
  busaRmStarted=cloud;
  for(bool local:{false,true})for(bool confirm:{false,true}){
   request.isLocal=local;request.confirmation=confirm?"YES":"NO";
   busaApi_rainmakerEnable(request);
   assert(request.status==(local&&confirm?410:403));
   assert(!prefs.pending&&prefs.writes==1);
   busaApi_rainmakerDisable(request);
   assert(request.status==(local&&confirm?200:403));
   assert(!prefs.pending&&prefs.writes==1);
  }
  busaApi_rainmakerStatus(request);assert(request.status==200&&request.noStore);
  assert(request.body.find("\"ble\":\"off\"")!=String::npos);
  assert(request.body.find("\"available\":false")!=String::npos);
  assert(request.body.find(cloud?"\"rainmaker\":\"running\"":"\"rainmaker\":\"stopped\"")!=String::npos);
 }
}
''','retired_ble_policy')

# Integration: a stale request cannot start BLE or interrupt a pending OTA boot.
setup=MAIN[MAIN.index('void setup(){'):MAIN.index('void loop(){')]
assert setup.index('busaCancelRetiredBleRequest();')<setup.index('busaConfirmRunningImage(busaNvsReady&&wifiRunning)')
assert MAIN.count('prefs.putBool("rmPairNext",false)')==1
assert 'prefs.putBool("rmPairNext",true)' not in MAIN
assert 'busaRmPairDeferred' not in MAIN and 'busaRmBleBootMode' not in MAIN and 'bleRestartAt' not in MAIN
assert 'WiFiProv' not in RAIN and 'WIFI_PROV_SCHEME_BLE' not in RAIN
assert 'busaRainMakerProvision' not in MAIN+RAIN and 'busaRmProvisionEvent' not in MAIN+RAIN
assert 'esp_ota_set_boot_partition(' not in MAIN
assert 'RMaker.enableOTA(' not in RAIN
assert 'busaRainMakerStart();' in MAIN and 'busaRainMakerPoll(now)' in MAIN
assert 'busaRmAutoCloud' in MAIN and 'prefs.getBool("rmCloudOn",false)' in MAIN
assert 'bluetooth_available' in MAIN
assert 'data-stab-btn="7"' not in MAIN and 'data-stab="7"' not in MAIN
assert 'rainmakerRefreshStatus' not in MAIN and "get('rmStart')" not in MAIN
for path in ('/api/rainmaker/enable','/api/rainmaker/disable','/api/rainmaker/status'):
    assert path in MAIN  # Legacy clients receive a deterministic retired response.
UI=(ROOT/'firmware/BUSA_Display_N4R8/BUSA_TouchUI.h').read_text()
assert 'Bluetooth · RainMaker' not in UI and 'Route::rainmakerEnable' not in UI
assert 'Route::rainmakerDisable' not in UI and 'Route::rainmakerStatus' not in UI
assert 'if(id==407)return;' in UI
assert '400,401,402,403,408,405,406,404,412' in UI
assert 'i<9' in UI[UI.index('void settings(){'):UI.index('static void dropdownOpened')]

# Legacy build entry points must be repeatable validators, never hidden code changes.
before={p:p.read_bytes() for p in SKETCH.iterdir() if p.is_file()}
for _ in range(2):
    for script in ['ble_cold_start_patch.py','ble_official_provisioning.py','busa_ble_ota_stability.py']:
        subprocess.run(['python3','ci/'+script],cwd=ROOT,check=True,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'},stdout=subprocess.DEVNULL)
assert before=={p:p.read_bytes() for p in SKETCH.iterdir() if p.is_file()}
print('PASS BLE retired: local/remote API policy, stale NVS cancellation, both menus, unchanged OTA boot policy and read-only validators')
