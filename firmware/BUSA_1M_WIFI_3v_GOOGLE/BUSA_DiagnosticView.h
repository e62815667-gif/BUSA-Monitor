#pragma once
#include <string>
#include <cstdio>
#include <ArduinoJson.h>
#include <BUSA_Presentation.h>

namespace busa_diag {
constexpr unsigned reportTab=7;
constexpr size_t maxText=8192;
inline bool validTab(unsigned tab){return tab<=reportTab;}
inline const char* title(unsigned tab){
    static const char* names[]={"Экран GUITION","Клавиатура 5×4 / ИК-пульт","Блок реле","Датчики T1–T4","Wi-Fi / Google","ESP32-S3","Расходомер охлаждающей воды"};
    return tab<reportTab?names[tab]:"Диагностический отчёт";
}
// Select only status fields used on the matching browser diagnostics panel.
inline void select(JsonDocument& f,unsigned tab){
    switch(tab){
        case 0:
            f["display_sleep"]=true;f["diagnostics"]["tft"]=true;f["display_diagnostics"]=true;break;
        case 1:
            f["modules"]["pcf8575"]=true;f["keypad"]=true;f["ir_remote"]=true;
            f["diagnostics"]["keyboard"]=true;f["diagnostics"]["i2c"]["ack_total"]=true;
            f["diagnostics"]["i2c"]["addresses"]=true;f["diagnostics"]["pcf8575"]=true;break;
        case 2:
            f["sound_alerts"]["channels"]=true;f["sound_alerts"]["buzzer"]["sound_on"]=true;break;
        case 3:
            f["diagnostics"]["onewire"]=true;break;
        case 4:
            f["station"]["connected"]=true;f["ap"]=true;f["performance"]["wifi_tx_power_dbm"]=true;
            f["google"]["configured"]=true;f["google"]["http"]=true;f["google"]["tls_error"]=true;break;
        case 5:
            f["firmware"]=true;f["uptime_ms"]=true;f["diagnostics"]["tft"]=true;f["diagnostics"]["esp32"]=true;
            f["diagnostics"]["wifi"]["ap_running"]=true;f["diagnostics"]["wifi"]["ap_clients"]=true;
            f["diagnostics"]["wifi"]["sta_connected"]=true;f["diagnostics"]["wifi"]["sta_rssi_dbm"]=true;
            f["diagnostics"]["water_flow"]=true;f["performance"]["cpu_mhz"]=true;
            f["performance"]["psram_total_bytes"]=true;f["performance"]["i2c_errors"]=true;
            f["performance"]["loop_worst_ms"]=true;break;
        case 6:
            f["diagnostics"]["water_flow"]=true;f["water"]=true;break;
        case reportTab:
            for(unsigned i=0;i<reportTab;++i)select(f,i);break;
    }
}
inline std::string val(JsonVariantConst v){
    if(v.isNull())return "—";
    if(v.is<const char*>()){const char* s=v.as<const char*>();return s&&*s?s:"—";}
    std::string s;serializeJson(v,s);return s.empty()?"—":s;
}
inline std::string yes(JsonVariantConst v,const char* on,const char* off){return v.is<bool>()?(v.as<bool>()?on:off):"—";}
inline std::string number(JsonVariantConst v,const char* unit){return v.isNull()?"—":val(v)+unit;}
inline std::string hex(JsonVariantConst v){
    if(!v.is<unsigned>())return "—";
    char text[16];std::snprintf(text,sizeof(text),"0x%02X",v.as<unsigned>());return text;
}
inline void line(std::string& out,const char* label,const std::string& value){out+=label;out+=": ";out+=value;out+='\n';}
inline std::string learned(JsonVariantConst q,unsigned count,const char* ready,const char* unready){
    if(q["learning"].is<bool>()&&q["learning"].as<bool>())return "Обучение "+val(q["step"])+"/"+std::to_string(count);
    return yes(q["ready"],ready,unready);
}
inline void screen(std::string& out,JsonVariantConst s){
    auto t=s["diagnostics"]["tft"],d=s["display_diagnostics"];
    line(out,"Состояние",yes(s["display_sleep"],"Погашен","Включён"));
    line(out,"Контроллер",val(t["profile"]));line(out,"Модель",val(t["model"]));
    line(out,"Разрешение",val(t["width"])+"×"+val(t["height"]));
    line(out,"Прошивка экрана",val(d["firmware"]));line(out,"UART",val(d["link"])+" · "+number(d["main_uart_configured_baud"]," бод"));
    line(out,"LCD",val(d["lcd_init"]));line(out,"Сенсор",val(d["touch_init"]));line(out,"microSD",val(d["sd_status"]));
    line(out,"UART RX/TX",val(d["main_uart_rx"])+" / "+val(d["main_uart_tx"]));
    line(out,"CRC / переполнения",val(d["main_uart_crc_errors"])+" / "+val(d["main_uart_overflow"]));
    out+="Изображение проверяется визуально.\n";
}
inline void keys(std::string& out,JsonVariantConst s){
    auto q=s["keypad"],d=s["diagnostics"],k=d["keyboard"],i=d["i2c"],p=d["pcf8575"],ir=s["ir_remote"];
    if(q["learning"].as<bool>()){
        line(out,"Состояние",learned(q,20,"Сохранена","НЕТ"));line(out,"Следующая клавиша",val(q["expected"]));
    }else if(ir["learning"].as<bool>()){
        line(out,"ИК-пульт",learned(ir,17,"Сохранён","Не обучен"));line(out,"Следующая кнопка",val(ir["expected"]));
    }
    line(out,"PCF8575",yes(s["modules"]["pcf8575"],"Найден","Нет"));
    if(!q["learning"].as<bool>()){line(out,"Состояние",learned(q,20,"Сохранена","НЕТ"));line(out,"Следующая клавиша",val(q["expected"]));}
    line(out,"Контакты",val(q["raw_pair"]));
    line(out,"Клавиатура",val(q["message"]));line(out,"PCF",hex(k["pcf_address"])+" · idle="+val(k["idle_hex"])+" · low="+val(k["low_hex"]));
    line(out,"Сканирование",val(k["raw_pair"])+" · ошибка="+val(k["scan_error"]));
    line(out,"I2C GPIO40/41",std::string("ACK total=")+val(i["ack_total"]));
    std::string addresses;for(JsonVariantConst a:i["addresses"].as<JsonArrayConst>()){if(!addresses.empty())addresses+=", ";addresses+=hex(a);}
    line(out,"Адреса",addresses.empty()?"—":addresses);
    line(out,"PCF8575",std::string("ACK=")+val(p["online"])+" read="+val(p["read_ok"])+" idle="+val(p["idle_pins_hex"]));
    out+="ИК-пульт\n";line(out,"Состояние",learned(ir,17,"Сохранён","Не обучен"));line(out,"Следующая кнопка",val(ir["expected"]));line(out,"Пульт",val(ir["message"]));
}
inline void relays(std::string& out,JsonVariantConst s){
    auto sound=s["sound_alerts"];static const char* names[]={"K1 · ТЭН откл.","K2 · Кран закрыт","K3 · Кран открыт","K4 · Авария"};
    for(unsigned i=0;i<4;++i){auto c=sound["channels"][i];line(out,names[i],yes(c["sound_on"],"Активен","Неактивен")+" · ВКЛ "+number(c["on_c"]," °C")+" · ВЫКЛ "+number(c["off_c"]," °C"));}
    line(out,"Зуммер T1/T2",yes(sound["buzzer"]["sound_on"],"ЗВУК","ОЖИДАНИЕ"));
    out+="Состояние звуковых выходов ESP32.\n";
}
inline void sensors(std::string& out,JsonVariantConst s){
    for(unsigned i=0;i<4;++i){auto p=s["diagnostics"]["onewire"][i];const std::string name="T"+std::to_string(i+1)+" GPIO"+val(p["gpio"]);
        line(out,name.c_str(),val(p["result"])+" · IDLE="+val(p["idle_gpio"])+" · AFTER="+val(p["after_reset_gpio"])+" · RESET="+val(p["presence"]));
        line(out,"ROM",val(p["rom"])+" · CRC="+val(p["rom_crc_ok"]));}
}
inline void network(std::string& out,JsonVariantConst s){
    line(out,"Wi-Fi STA",yes(s["station"]["connected"],"Подключен","Нет связи"));
    line(out,"AP",yes(s["ap"]["enabled"],"Работает","Нет")+" · "+val(s["ap"]["ip"]));
    line(out,"Мощность TX",number(s["performance"]["wifi_tx_power_dbm"]," dBm"));
    auto g=s["google"];line(out,"Google",yes(g["configured"],"Настроен","Не настроен")+" · HTTP "+val(g["http"])+" · TLS "+val(g["tls_error"]));
}
inline void esp(std::string& out,JsonVariantConst s){
    auto d=s["diagnostics"],t=d["tft"],e=d["esp32"],w=d["wifi"],f=d["water_flow"],p=s["performance"];
    line(out,"Прошивка",s["firmware"].is<const char*>()?busa_presentation::firmwareLabel(s["firmware"].as<const char*>()):"—");char time[32];if(s["uptime_ms"].is<uint32_t>()){busa_presentation::duration(time,sizeof(time),s["uptime_ms"].as<uint32_t>());line(out,"Время работы",time);}else line(out,"Время работы","—");
    line(out,"TFT",val(t["profile"])+" · rotation="+val(t["rotation"])+" · init="+val(t["init_sent"]));
    line(out,"ESP32",val(e["chip"])+" · heap="+val(e["free_heap_bytes"])+" · flash="+val(e["flash_bytes"])+" · reset="+val(e["reset_reason_code"]));
    line(out,"Wi-Fi",std::string("AP=")+val(w["ap_running"])+" · clients="+val(w["ap_clients"])+" · STA="+val(w["sta_connected"])+" · RSSI="+val(w["sta_rssi_dbm"]));
    line(out,"YF-S401 GPIO15",std::string("input=")+val(f["input_level"])+" · pulses="+val(f["pulses"])+" · "+val(f["status"]));
    line(out,"CPU / PSRAM",number(p["cpu_mhz"]," МГц")+" / "+number(p["psram_total_bytes"]," байт"));
    line(out,"I2C ошибок / макс. цикл",val(p["i2c_errors"])+" / "+number(p["loop_worst_ms"]," мс"));
}
inline void flow(std::string& out,JsonVariantConst s){
    auto f=s["diagnostics"]["water_flow"],w=s["water"];
    line(out,"GPIO15",val(f["status"]));line(out,"Импульсы",val(f["pulses"]));line(out,"Отброшенные фронты",val(f["rejected_edges"]));
    line(out,"Последние",number(w["sample_window_ms"]," мс")+" · "+number(w["pulses_window"]," имп")+" / "+val(w["rejected_edges_window"])+" отброшено");
    line(out,"Коэффициент",number(w["pulses_per_litre"]," имп/л")+" ("+(w["coefficient_source"]=="manual"?"ручной":w["coefficient_source"]=="passport"?"паспортный":"—")+")");
    line(out,"Калибровка по мерной ёмкости",yes(w["calibrated"],"Подтверждена","Не подтверждена"));
    line(out,"Учтённый объём",number(w["total_l_estimate"]," л")+(w["volume_complete"].is<bool>()&&w["volume_complete"]==false?" (неполный, были помехи)":""));
    line(out,"Расход (оценка)",number(w["lpm"]," л/мин"));if(w["credible"].is<bool>()&&w["credible"]==false)out+="ИЗМЕРЕНИЕ НЕДОСТОВЕРНО\n";
    out+="Паспорт YF-S401: 5880 имп/л.\n";
}
inline std::string render(JsonVariantConst s,unsigned tab){
    std::string out;out.reserve(tab==reportTab?4096:1024);
    using View=void(*)(std::string&,JsonVariantConst);
    static const View views[]={screen,keys,relays,sensors,network,esp,flow};
    if(tab<reportTab)views[tab](out,s);
    else if(tab==reportTab){for(unsigned i=0;i<reportTab;++i){out+=title(i);out+='\n';views[i](out,s);out+='\n';}}
    return out;
}
} // namespace busa_diag
