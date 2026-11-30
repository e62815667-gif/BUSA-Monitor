"""Exercise MAIN capability checks against both actual DISPLAY release IDs."""
from pathlib import Path
import re, subprocess, tempfile
root=Path(__file__).resolve().parents[1]
main=(root/'firmware/BUSA_1M_WIFI_3v_GOOGLE/BUSA_DisplayLink.h').read_text()
ino=(root/'firmware/BUSA_Display_N4R8/BUSA_Display_N4R8.ino').read_text()
versions=re.findall(r'displayVersion\[\]="([^"]+)"',ino)
assert len(versions)==2
functions=main[main.index('static bool keypadCapable()'):main.index('static bool nav4Capable()')]
code='#include <cstring>\n#include <cassert>\n#include <cstdio>\nstatic char displayFirmware[40];\nstatic bool online=true;\nstatic bool linkActive(){return online;}\n'+functions+'\nint main(){\n'
for version in versions:
    assert len(version.encode())+1<=40
    assert version.startswith('BUSA-DISPLAY-N4R8-OTA1-')
    code+='std::strcpy(displayFirmware,"'+version+'");assert(keypadCapable());assert(nav5Capable());\n'
code+='online=false;assert(!keypadCapable());assert(!nav5Capable());std::puts("PASS actual DISPLAY release IDs retain MAIN keypad and N5 capabilities; offline stays disabled");}\n'
with tempfile.TemporaryDirectory() as tmp:
    p=Path(tmp);(p/'version.cpp').write_text(code)
    subprocess.run(['g++','-std=c++11','-Wall','-Wextra','-Werror',str(p/'version.cpp'),'-o',str(p/'version')],check=True)
    subprocess.run([str(p/'version')],check=True)
