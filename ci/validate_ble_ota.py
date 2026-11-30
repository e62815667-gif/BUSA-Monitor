"""Validate the canonical FIX3 sources without rewriting a single source byte."""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
SKETCH = ROOT/'firmware/BUSA_1M_WIFI_3v_GOOGLE'


def validate():
    main=(SKETCH/'BUSA_Main.h').read_text()
    rain=(SKETCH/'BUSA_RainMaker.h').read_text()
    ota=(SKETCH/'BUSA_OtaBoot.h').read_text()
    assert sum(main.count(v) for v in ['14v9-N16R8-RM-BLE-FIX3-20261105','14v9-N16R8-RM-TELEM1-20261105','14v9-N16R8-RM-TELEM2-20261105','14v9-N16R8-RM-CALC1-20261105','14v9-N16R8-RM-CALC2-20261105','14v9-N16R8-RM-CALC3-WIFI1-20261105','14v9-N16R8-RM-CALC4-WIFI1-20261105','14v9-N16R8-RM-CALC4-WIFI1-UI5-20261106','14v9-N16R8-RM-CALC4-WIFI1-UI6-20261106','14v9-N16R8-RM-CALC4-WIFI1-UI7-20261106','14v9-N16R8-RM-CALC4-WIFI1-UI8-20261107','14v9-N16R8-RM-CALC4-WIFI1-UI9-20261107','14v9-N16R8-RM-CALC4-WIFI1-UI10-20261107','14v9-N16R8-RM-CALC4-WIFI1-UI11-20261107','14v9-N16R8-RM-CALC4-WIFI1-UI12-20261108','14v9-N16R8-RM-CALC4-WIFI1-UI13-20261114','14v9-N16R8-RM-CALC4-WIFI1-UI14-20261114','14v9-N16R8-RM-CALC4-WIFI1-UI15-20261114','14v9-N16R8-RM-CALC4-WIFI1-UI16-CUBE1-20261121'])==1
    assert 'busaCancelRetiredBleRequest();' in main
    assert 'prefs.putBool("rmPairNext",false)' in main and 'prefs.putBool("rmPairNext",true)' not in main
    assert 'busaRmPairDeferred' not in main and 'busaRmBleBootMode' not in main
    assert 'busaConfirmRunningImage(busaNvsReady&&wifiRunning)' in main
    assert 'esp_ota_set_boot_partition(' not in main+ota
    assert 'esp_ota_mark_app_valid_cancel_rollback()' in ota
    assert 'ESP_OTA_IMG_PENDING_VERIFY' in ota
    assert 'PROV_BUSA_%04X' in main and 'PROV_BUSA_%04X' in rain
    assert 'WiFiProv' not in rain and 'WIFI_PROV_SCHEME_BLE' not in rain
    assert 'busaRainMakerProvision' not in main+rain
    assert 'RMaker.enableOTA(' not in rain  # Existing local OTA only; no new cloud installer.
    assert 'busaRainMakerStart();' in main and 'busaRainMakerPoll(now)' in main
    for feature in ['WiFi.softAP(', 'launchGoogleCloud()', 'sampleFlow(now)',
                    'sampleTemperatures(now)', 'busa_display_link::begin()', 'pollKeys(now)',
                    'void uploadOTA()', 'server.on("/api/status"', 'busaRainMakerApply()']:
        assert feature in main,feature
    if 'BUSA_WifiScan.h' in main:
        scan=(SKETCH/'BUSA_WifiScan.h').read_text()
        assert main.count('WiFi.scanNetworks')==0 and scan.count('esp_wifi_scan_start(')==1
        assert 'wifi_scan_config_t config={}' in scan
    else:assert main.count('WiFi.scanNetworks')==1
    assert 'KPIN[4]={7,6,5,4}' in main
    assert 'busaRainMakerPoll(now)' in main
    assert (SKETCH/'partitions.csv').read_text().count('0x300000')==2
    print('PASS canonical source: BLE retired, no boot reselection, approved features retained')


if __name__=='__main__':
    validate()
