from pathlib import Path
import re, subprocess, tempfile
root=Path(__file__).resolve().parents[1]
main=(root/'firmware/BUSA_1M_WIFI_3v_GOOGLE/BUSA_Main.h').read_text()
# The actual loop must no longer invoke the blocking stock transport.
assert 'BusaHttpServer server(80);' in main, 'stock synchronous HTTP server remains in loop'
assert 'server.startWorker();' in main, 'network worker is never started'
assert 'server.pollApplication();' in main and 'server.handleClient();' not in main[main.index('void loop(){'):]
assert 'http_worker_worst_ms' in main and 'http_worker_enabled' in main
# Hardware mapping, endpoint names, UART/display compatibility must be preserved.
assert 'constexpr uint8_t TPIN[4]={16,17,18,21};' in main
assert 'constexpr uint8_t COLLECTION_GPIO=1;' in main
assert 'server.on("/api/ota/upload",HTTP_POST' in main
assert 'server.on("/api/display-ota/upload",HTTP_POST' in main
assert 'collectionMeter.sample(now,collectionPulses());' in main
print('PASS: latency integration and existing endpoint contract')

# N6 changes presentation only: retain N5 navigation and the compact UART
# status contract on both Arduino cores. Exercise the real capability gates.
link=(root/'firmware/BUSA_1M_WIFI_3v_GOOGLE/BUSA_DisplayLink.h').read_text()
session=(root/'firmware/BUSA_Display_N4R8/BUSA_DisplaySession.h').read_text()
assert 'Serial1.begin(baud,SERIAL_8N1,mainRx,mainTx)' in link
assert 'Serial1.begin(baud,SERIAL_8N1,displayRx,displayTx)' in session
assert 'if(busa_display_link::compactStatusCapable())' in main
names=('linkActive','keypadCapable','nav5Capable','nav4Capable','compactStatusCapable')
functions='\n'.join(re.search(r'^static bool '+name+r'\(\)\{[^\n]+\}',link,re.M).group() for name in names)
code=r'''
#include "BUSA_DisplayProtocol.h"
#include <cassert>
using namespace busa_uart;
static bool ready=true,haveDiagnostic=true;
static uint32_t now=1000,lastDiagnostic=1000;
static uint32_t millis(){return now;}
static char displayFirmware[versionBytes]={};
'''+functions+r'''
static void check(const char* version,bool keys,bool nav4,bool nav5,bool compact){
    assert(strlen(version)<sizeof(displayFirmware));
    strcpy(displayFirmware,version);
    assert(keypadCapable()==keys);
    assert(nav4Capable()==nav4);
    assert(nav5Capable()==nav5);
    assert(compactStatusCapable()==compact);
}
int main(){
    static_assert(baud==115200,"owner-approved UART speed");
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I5-P2-N3-HW2",true,false,false,true);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I5-P2-N4-HW2",true,true,false,true);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I5-P2-N5-HW2",true,true,true,true);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I5-P2-N6-HW2",true,true,true,true);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I4-P2-N6-HW2",true,true,true,true);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I5-P3-N6-HW2",true,true,true,true);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I4-P3-N6-HW2",true,true,true,true);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I5-P4-N6-HW2",true,true,true,true);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I4-P4-N6-HW2",true,true,true,true);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I5-P5-N6-HW2",true,true,true,true);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I4-P5-N6-HW2",true,true,true,true);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I5-P6-N6-HW2",true,true,true,true);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I4-P6-N6-HW2",true,true,true,true);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I5-P2-N7-HW2",true,false,false,false);
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I5-P2",false,false,false,false);
    now=lastDiagnostic+staleMs+1;
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I5-P2-N6-HW2",false,false,false,false);
    now=lastDiagnostic;haveDiagnostic=false;
    check("BUSA-DISPLAY-N4R8-OTA1-BD2-I5-P2-N6-HW2",false,false,false,false);
}
'''
with tempfile.TemporaryDirectory() as d:
    cpp=Path(d)/'capabilities.cpp';cpp.write_text(code);exe=Path(d)/'capabilities'
    subprocess.run(['g++','-std=c++11','-Wall','-Wextra','-Werror','-I'+str(root/'firmware/common/src'),str(cpp),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('PASS UART N3/N4/N5/N6 compatibility, stale session and common baud')
