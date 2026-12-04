"""Static layout/contract guard; physical typography and touch still need testing."""
from pathlib import Path
import re
root=Path(__file__).resolve().parents[1]
u=(root/'firmware/BUSA_Display_N4R8/BUSA_TouchUI.h').read_text()
home=u[u.index('    void home(){'):u.index('    void temperatures(){')]
assert 'panel(middle,151,144)' not in home, 'legacy opaque temperature cards'
nums=dict((k,int(v)) for k,v in re.findall(r'\b(TOP|NAV|PAD|GAP|SCENE|METRICS|RELAYS)=(\d+)',u))
assert nums['TOP']+nums['NAV']+2*nums['PAD']+nums['SCENE']==272
assert 'lv_img_set_antialias(im,true)' in home
assert 'homeArt_=plain(lv_scr_act(),BUSA_ASSET_W,BUSA_ASSET_H)' in home, 'full size art must be independent of clipped scene'
assert 'lv_obj_set_pos(homeArt_,(WIDTH-BUSA_ASSET_W)/2,HEIGHT-NAV-BUSA_ASSET_H)' in home, 'approved image is centered within the screen'
assert 'lv_obj_move_foreground(touchModal_)' in home, 'modal must stay above image'
assert 'if(homeArt_){lv_obj_del(homeArt_);homeArt_=nullptr;}' in u, 'art must not leak across pages'
assert nums['SCENE']==192
assert 'plain(scene,118,46)' in u
assert 'const int xs[]={4,4,352,352},ys[]={48,2,48,2}' in u
assert 'lv_obj_set_pos(homeAlarm_,184,0)' in home
assert 'live_[0]=at(scene,"—",7,172,&busa_font)' in home
assert 'live_[1]=at(scene,"—",347,172,&busa_font)' in home
assert 'setBg(statusDots_[i]' in u and 'homeTempFrames_[i]' in u and 'homeAlarm_' in u
for text in ('ТЭН откл.','ТЭН вкл.','Кран закрыт','Кран открыт','Авария','Объём','Отбор'):
    assert text in u
assert 'Тихо' not in u
assert 'lv_obj_clear_flag(body_,LV_OBJ_FLAG_SCROLLABLE)' in u
assert 'busa_font_small' in u and 'busa_font_value' in u
diag=u[u.index('    void diagnosticView(){'):u.index('    void settings(){')]
expected=['Экран','Клавиатура','Реле','Датчики','Wi-Fi / Google','ESP32','Расходомер']
web=(root/'firmware/BUSA_1M_WIFI_3v_GOOGLE/BUSA_Main.h').read_text()
assert re.findall(r'data-diag-btn="[^"]+"[^>]*>([^<]+)<',web)==expected
assert re.search(r'static const char\* tabs\[\]=\{([^}]+)\}',diag).group(1).replace('"','').split(',')==expected
assert 'button(r,tabs[i],420+i,156)' in diag and 'button(r,tabs[6],426,235)' in diag
assert 'button(r,"ИК-пульт",435,235)' in diag
learning=diag[diag.index('}else if(diagnosticTab_==1||diagnosticTab_==8)'):diag.index('}else if(diagnosticTab_==5||diagnosticTab_==7)')]
assert 'pagedResult' not in learning and 'Предыдущая' not in learning and 'Следующая' not in learning
assert 'currentMode(button(selector,"Клавиатура 5×4",421,235)' in learning
assert 'currentMode(button(selector,"ИК-пульт",435,235)' in learning
assert 'pagedResult' in diag and 'if(sub_==6){diagnosticView();return;}' in u
assert 'lv_keyboard_set_textarea(self->keyboard_,self->touchEditor_)' in u
assert 'lv_obj_set_height(self->body_,HEIGHT-TOP-128)' not in u
print('PASS: native 480x272 layout contract, labels, fonts, and keyboard bounds')

# DESIGN-003 regression: labels follow real routed sound outputs, not configured thresholds.
assert 'clock_=at(top,"—",124,5,&busa_font)' in u, 'date must be at top, to right of BUSA MONITOR'
assert 'lv_obj_set_width(title,116)' in u and 'lv_obj_set_width(clock_,146)' in u
assert 'auto* pillLabel=at(p,names[i],15,2,&busa_font_small)' in u
assert 'lv_obj_set_width(pillLabel,46);lv_obj_set_style_text_align(pillLabel,LV_TEXT_ALIGN_CENTER,0)' in u
assert 'channels[1]["sound_on"]' in u and 'channels[2]["sound_on"]' in u and 'channels[3]["sound_on"]' in u
assert 'const bool triggered=k2||k3||alarmOn;' in u and 'const bool normal=known&&!triggered;' in u
assert 'const bool marked[]={waterAlert,columnAlert,k3,alarmOn};' in u
assert 'const bool normal=known&&cubeOn&&!topOn;' not in u
print('PASS DESIGN-003 header and sound-state contract')
