#include "../firmware/BUSA_1M_WIFI_3v_GOOGLE/BUSA_DiagnosticView.h"
#include <cassert>
#include <iostream>
using namespace busa_diag;
int main(){
    const char* raw=R"JSON({"device":"BUSA-1M-001","firmware":"test-build","uptime_ms":3660000,"display_sleep":false,"display_diagnostics":{"link":"CONNECTED","main_uart_configured_baud":115200,"main_uart_rx":123,"main_uart_tx":124,"main_uart_crc_errors":0,"main_uart_overflow":0},"diagnostics":{"tft":{"profile":"GUITION","model":"JC4827W543R_I","width":480,"height":272},"keyboard":{"pcf_address":32,"idle_hex":"ffff","low_hex":"0","raw_pair":"P0-P1","scan_error":0},"i2c":{"ack_total":19,"addresses":[32]},"pcf8575":{"online":true,"read_ok":true,"idle_pins_hex":"ffff"},"onewire":[{"gpio":16,"result":"OK","idle_gpio":1,"after_reset_gpio":1,"presence":true,"rom":"28AA","rom_crc_ok":true},{"gpio":17,"result":"LINE_LOW"},{"gpio":18,"result":"OK"},{"gpio":21,"result":"CRC_ERROR"}],"esp32":{"chip":"ESP32-S3","free_heap_bytes":200000,"flash_bytes":16777216,"reset_reason_code":1},"wifi":{"ap_running":true,"ap_clients":1,"sta_connected":true,"sta_rssi_dbm":-45},"water_flow":{"status":"OK","pulses":1234,"rejected_edges":7,"input_level":1}},"modules":{"pcf8575":true},"keypad":{"learning":true,"step":3,"expected":"F2","raw_pair":"P0-P1","message":"next"},"ir_remote":{"ready":true,"learning":false,"expected":"","message":"Пульт готов"},"sound_alerts":{"channels":[{"sound_on":true,"on_c":22,"off_c":21},{"sound_on":false},{"sound_on":false},{"sound_on":true}],"buzzer":{"sound_on":false}},"station":{"connected":true,"password":"NOT_FOR_DISPLAY"},"ap":{"enabled":true,"ip":"192.168.4.1"},"performance":{"wifi_tx_power_dbm":19.5,"cpu_mhz":240,"psram_total_bytes":8388608,"i2c_errors":0,"loop_worst_ms":20},"google":{"configured":true,"http":302,"tls_error":0,"token":"NOT_FOR_DISPLAY"},"water":{"sample_window_ms":1000,"pulses_window":98,"rejected_edges_window":2,"pulses_per_litre":5880,"coefficient_source":"passport","calibrated":true,"total_l_estimate":10.5,"volume_complete":false,"lpm":1.25,"credible":false}})JSON";
    const char* needles[]={"UART: CONNECTED · 115200 бод","Обучение 3/20","K1 · ТЭН откл.: Активен","T4 GPIO21: CRC_ERROR","HTTP 302","Время работы: 1ч01мин","Импульсы: 1234"};
    for(unsigned tab=0;tab<=reportTab;++tab){
        JsonDocument filter,data;select(filter,tab);assert(!filter.overflowed());
        assert(!deserializeJson(data,raw,DeserializationOption::Filter(filter)));
        assert(data["station"]["password"].isNull()&&data["google"]["token"].isNull());
        auto text=render(data.as<JsonVariantConst>(),tab);assert(!text.empty()&&text.size()<=maxText);
        assert(text.find("NOT_FOR_DISPLAY")==std::string::npos);
        if(tab<reportTab)assert(text.find(needles[tab])!=std::string::npos);
        else for(auto* needle:needles)assert(text.find(needle)!=std::string::npos);
        if(tab==1){assert(text.find("Контакты: P0-P1")!=std::string::npos);assert(text.find("0x20")!=std::string::npos);assert(text.find("Сохранён")!=std::string::npos);}
        if(tab==3)assert(text.find("ROM: 28AA · CRC=true")!=std::string::npos);
        if(tab==6){assert(text.find("неполный")!=std::string::npos);assert(text.find("ИЗМЕРЕНИЕ НЕДОСТОВЕРНО")!=std::string::npos);}
    }
    JsonDocument learning;assert(!deserializeJson(learning,raw));
    auto first=render(learning.as<JsonVariantConst>(),1);
    assert(first.find("Состояние: Обучение 3/20\nСледующая клавиша: F2\n")==0);
    learning["keypad"]["learning"]=false;learning["ir_remote"]["learning"]=true;learning["ir_remote"]["step"]=4;learning["ir_remote"]["expected"]="5";
    first=render(learning.as<JsonVariantConst>(),1);
    assert(first.find("ИК-пульт: Обучение 4/17\nСледующая кнопка: 5\n")==0);
    JsonDocument missing;assert(render(missing.as<JsonVariantConst>(),0).find("Состояние: —")!=std::string::npos);
    assert(render(missing.as<JsonVariantConst>(),2).find("Неактивен")==std::string::npos);
    assert(!validTab(8)&&render(missing.as<JsonVariantConst>(),8).empty());
    std::cout<<"PASS seven diagnostics groups, all-module report, missing-data handling and no credential exposure\n";
}
