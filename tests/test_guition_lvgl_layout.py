"""Host LVGL 8.4 layout regression test with generated production fonts.
Builds the exact production widget helpers and page builders, with only
transport and calculator arithmetic stubbed (not layout or font metrics).
The hardware's LCD/touch/photographic acceptance remains separate.
"""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import subprocess, sys, tempfile
root=Path(__file__).resolve().parents[1]
sketch=root/'firmware/BUSA_Display_N4R8'
u=(sketch/'BUSA_TouchUI.h').read_text()
# Manual discovery and a neutral unselected state are requirements, not styling guesses.
import re
assert len(re.findall(r'(?<![\w])selected\(',u))==2, 'green selection must only be the root navigation cursor'
assert 'networkCount_=0;chart_=nullptr;' in u
assert 'lv_dropdown_set_options(wifiList_,"Обновите список")' in u
assert 'String options="Выберите сеть"' in u
assert 'if(i>0&&i<=networkCount_)' in u and 'networks_[i-1]' in u
assert u.count('{"start","1"},{"fresh","1"}')==1 and 'case 203:' in u
assert 'if(scanPending_&&!waiting_' in u
assert 'String("Wi-Fi: ")' not in u
# Reuse exact production implementations instead of duplicating their dimensions.
def between(a,b):
    return u[u.index(a):u.index(b,u.index(a))]
helpers=between('    static const char* sensor(', '    static void flush(')
widgets=between('    lv_obj_t* label(', '    void navIcon(')
status=between('    lv_obj_t* statusLabel(', '    void graphAxes(')
calc=between('    static const char* calcTitle(', '    void rememberCalc()')+between('    void calculator(){','    void pageText(){')
prelude=r'''
#include <lvgl.h>
#include "BUSA_TouchKeys.h"
#include "BUSA_FocusOrder.h"
#include <BUSA_KeyEvents.h>
#include <BUSA_IrKeys.h>
#include "BUSA_NavIcons.h"
#include "BUSA_GraphView.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
using String=std::string;
constexpr int WIDTH=480,HEIGHT=272;
LV_FONT_DECLARE(busa_font);
LV_FONT_DECLARE(busa_font_small);
LV_FONT_DECLARE(busa_font_value);
LV_FONT_DECLARE(busa_font_nav);
LV_FONT_DECLARE(busa_font_nav_fit);
struct JsonStub { JsonStub operator[](const char*) const {return {};} JsonStub operator[](int) const {return {};} };
struct SessionStub {JsonStub snapshot()const{return {};}};
struct UiTest {
    static constexpr uint32_t colors_[4]={0x38bdf8,0x53d486,0xf4c84a,0xff6473};
    uint8_t theme_=2; int calcMode_=0; bool geometryExpanded_=true;
    String geometrySummary()const{return "Размеры куба: 40 × 80 см · изменить";}
    lv_obj_t *body_=nullptr,*nav_=nullptr,*pageStatus_=nullptr,*resultLabel_=nullptr;
    lv_obj_t *fields_[8]={},*live_[16]={},*homeTempFrames_[4]={}; String calcInput_[4][5]; SessionStub session_;
    lv_obj_t *touchModal_=nullptr,*touchTitle_=nullptr,*touchEditor_=nullptr,*keyboard_=nullptr;
    static void keyboardEvent(lv_event_t*){}
    lv_img_dsc_t navArt_[6]{};lv_obj_t* navButtons_[6]={};
    lv_obj_t *clock_=nullptr,*statusDots_[3]={};
    int diagnosticTab_=-1;bool diagReadDue_=false,diagDataAvailable_=false;
    unsigned pageLines_=5;lv_obj_t* pageCounter_=nullptr;String pageContent_;
    void pageText(){set(resultLabel_,pageContent_);}
    std::vector<lv_obj_t*> controls;
    bool sectionEntered_=false;int page_=0;
    static void event(lv_event_t*){} static void textFocus(lv_event_t*){}
    void registerKey(lv_obj_t* o,int,int){controls.push_back(o);}
    static String value(JsonStub){return {};}
    void calculate(bool){}
    int graphKind_=0;static constexpr int graphMinutes_=5;bool graphDirty_=false;
    lv_obj_t *chart_=nullptr,*graphNotice_=nullptr,*graphUnit_=nullptr,*graphLegend_[4]={},*graphPlots_[4]={},*graphY_[4][4]={};lv_chart_series_t* series_[4]={};
    void requestGraph(){} void set(lv_obj_t* l,const String& s){if(l)lv_label_set_text(l,s.c_str());}
'''

input_harness=r'''
struct InputTest {
    struct Session {bool connected()const{return true;}} session_;
    lv_obj_t *touchTarget_=nullptr,*touchEditor_=nullptr,*touchModal_=nullptr,*touchTitle_=nullptr,*keyboard_=nullptr,*keyEdit_=nullptr,*testOverlay_=nullptr;
    lv_obj_t* fields_[8]={},*wifiList_=nullptr;
    bool displaySleeping_=false,calibrating_=false,waiting_=false,formValid_=true,keyDropdown_=false,sectionEntered_=true;
    int page_=4,sub_=-1,calcMode_=0,volumeResetPending_=0,keyConfirm_=-1,keyFocus_=-1,keyCount_=0,lastTapKey_=-1,tapMode_=0;
    int diagnosticTab_=-1;size_t tapIndex_=0;uint32_t lastTapAt_=0,viewGeneration_=0;uint16_t keyOriginalChoice_=0;
    String keyOriginal_;lv_obj_t* calcNotes_=nullptr;unsigned calculates=0;int lastAction=-1;
    void focusStyle(lv_obj_t*,uint8_t){}
    void syncNavFocus(){}
    void keyHint(const String&){}
    void adjustCalibrationKey(lv_obj_t*,uint8_t){assert(false);}
    bool keySaveReference(int,bool){return true;}
    void calculate(bool=true){++calculates;}
    void calcConditions(){calcNotes_=nullptr;}
    void clearCalc(){lv_textarea_set_text(fields_[0],"");}
    void action(int id){lastAction=id;}
''' + between('    struct KeyControl', '    void keyHint(') + r'''
    KeyControl keyControls_[64]={};
''' + between('    void cancelKeyEdit(', '    bool keySaveReference(') + between('    void editTextKey(', '    void showDisplayTest(') + between('    static void textFocus(', '    lv_obj_t* label(').replace('static_cast<Interface*>','static_cast<InputTest*>') + r'''
    void verify(){
        lv_obj_clean(lv_scr_act());auto* parent=lv_obj_create(lv_scr_act());
        auto* caption=lv_label_create(parent);lv_label_set_text(caption,"Input");
        fields_[0]=lv_textarea_create(parent);lv_textarea_set_one_line(fields_[0],true);
        lv_textarea_set_accepted_chars(fields_[0],"0123456789.-,");
        touchModal_=lv_obj_create(lv_scr_act());touchTitle_=lv_label_create(touchModal_);touchEditor_=lv_textarea_create(touchModal_);
        keyboard_=lv_keyboard_create(touchModal_);busa_touch_keys::configure(keyboard_);
        lv_obj_add_event_cb(fields_[0],textFocus,LV_EVENT_CLICKED,this);
        lv_obj_add_event_cb(keyboard_,keyboardEvent,LV_EVENT_VALUE_CHANGED,this);
        registerKey(fields_[0],1,0);focusKey(0);
        busa_ir::Map map;uint64_t codes[busa_ir::count];for(size_t i=0;i<busa_ir::count;++i)codes[i]=busa_ir::identity(1,42,uint16_t(i+1));assert(map.load(codes));
        busa_ir::Press press;busa_keys::Ring ring;ring.begin(123);busa_keys::Cursor cursor;
        uint32_t now=0;assert(cursor.consume(123,0,nullptr,0,[&](const busa_keys::Event&){assert(false);})==busa_keys::Result::baseline);
        auto deliver=[&](uint8_t code){ring.push(code,now);const auto& key=ring.oldest(ring.size()-1);busa_keys::Event ev={key.seq,0,key.code};assert(cursor.consume(123,ring.head(),&ev,1,[&](const busa_keys::Event& e){physicalKey(e.code,now);})==busa_keys::Result::applied);};
        auto ir=[&](size_t i){now+=500;auto emit=[&](int k){deliver(uint8_t(k));};press.frame(codes[i],map.action(codes[i]),false,now,emit);press.expire(now+351,emit);};
        auto matrix=[&](uint8_t pos){now+=500;deliver(busa_keys::matrixCode(pos));};
        lv_textarea_set_text(fields_[0],"");
        ir(0);assert(keyEdit_==fields_[0]); // a digit on a focused field enters edit immediately
        for(size_t i=1;i<10;++i)ir(i);
        assert(!strcmp(lv_textarea_get_text(fields_[0]),"1234567890"));
        ir(16);assert(!strcmp(lv_textarea_get_text(fields_[0]),"123456789"));
        ir(12);ir(13);ir(10);ir(11);ir(14);assert(!keyEdit_&&calculates==1);
        lv_event_send(fields_[0],LV_EVENT_CLICKED,nullptr);assert(touchTarget_==fields_[0]);
        busa_touch_keys::apply(keyboard_,touchEditor_,"Очистить");
        for(size_t i=0;i<10;++i)ir(i);
        assert(!strcmp(lv_textarea_get_text(touchEditor_),"1234567890"));
        ir(12);ir(16);assert(!strcmp(lv_textarea_get_text(touchEditor_),"123456780"));
        ir(13);ir(10);ir(11);
        busa_touch_keys::apply(keyboard_,touchEditor_,",");matrix(4);
        assert(!strcmp(lv_textarea_get_text(touchEditor_),"123456780,1"));
        ir(14);assert(!touchTarget_&&!strcmp(lv_textarea_get_text(fields_[0]),"123456780,1"));
        lv_event_send(fields_[0],LV_EVENT_CLICKED,nullptr);
        matrix(0);for(uint8_t p:{4,5,6,8,9,10,12,13,14,17})matrix(p);
        assert(!strcmp(lv_textarea_get_text(touchEditor_),"1234567890"));
        matrix(16);matrix(18);matrix(7);matrix(11);matrix(2);assert(!strcmp(lv_textarea_get_text(touchEditor_),"123456789"));
        matrix(3);assert(!touchTarget_&&!strcmp(lv_textarea_get_text(fields_[0]),"123456780,1"));
        lv_event_send(fields_[0],LV_EVENT_CLICKED,nullptr);matrix(0);matrix(4);matrix(19);assert(!touchTarget_&&!strcmp(lv_textarea_get_text(fields_[0]),"1"));
        lv_event_send(fields_[0],LV_EVENT_CLICKED,nullptr);ir(0);ir(15);assert(!touchTarget_&&!strcmp(lv_textarea_get_text(fields_[0]),"1"));
        lv_event_send(fields_[0],LV_EVENT_CLICKED,nullptr);matrix(15);assert(!touchTarget_);
        // Text entry uses the same editor and switches between modes without swallowing digits.
        lv_textarea_set_accepted_chars(fields_[0],nullptr);lv_textarea_set_text(fields_[0],"");
        lv_event_send(fields_[0],LV_EVENT_CLICKED,nullptr);ir(1);assert(!strcmp(lv_textarea_get_text(touchEditor_),"a"));
        ir(11);ir(11);ir(1);assert(!strcmp(lv_textarea_get_text(touchEditor_),"a2"));
        busa_touch_keys::apply(keyboard_,touchEditor_,"B");ir(16);assert(!strcmp(lv_textarea_get_text(touchEditor_),"a2"));
        ir(14);assert(!strcmp(lv_textarea_get_text(fields_[0]),"a2"));
        // A real dropdown and password field, navigated using the existing IR transport.
        page_=5;sub_=1;keyCount_=0;keyFocus_=-1;sectionEntered_=true;
        lv_obj_t* dropdown=wifiList_=lv_dropdown_create(parent);
        lv_dropdown_set_options(dropdown,"Select network\niPhone 16\nTest AP");
        registerKey(dropdown,2,0);registerKey(fields_[0],1,0);
        lv_textarea_set_text(fields_[0],"");lv_textarea_set_password_mode(fields_[0],true);
        assert(lv_dropdown_get_selected(dropdown)==0);
        focusKey(0);deliver(19);assert(keyEdit_==dropdown&&lv_dropdown_is_open(dropdown));
        deliver(11);assert(lv_dropdown_get_selected(dropdown)==1);
        deliver(11);assert(lv_dropdown_get_selected(dropdown)==2);
        deliver(15);assert(!keyEdit_&&!lv_dropdown_is_open(dropdown)&&lv_dropdown_get_selected(dropdown)==0);
        deliver(19);deliver(11);deliver(19);assert(!keyEdit_&&lv_dropdown_get_selected(dropdown)==1&&keyFocus_==0);
        focusKey(1);deliver(19);deliver(11);deliver(11);deliver(4);deliver(5);deliver(21);deliver(19);
        assert(!keyEdit_&&!strcmp(lv_textarea_get_text(fields_[0]),"1")&&keyFocus_==1);
        // The real scan action is reachable by both matrix and IR, then choices open only while scan stays focused.
        auto* scan=lv_btn_create(parent);registerKey(scan,0,203);focusAction(203);
        matrix(19);assert(lastAction==203);lastAction=-1;ir(14);assert(lastAction==203);
        offerWifiChoices();assert(keyEdit_==dropdown&&lv_dropdown_is_open(dropdown));
        matrix(11);matrix(19);assert(!keyEdit_&&!lv_dropdown_is_open(dropdown));
        focusAction(203);offerWifiChoices();closeWifiList();assert(!keyEdit_&&!lv_dropdown_is_open(dropdown));
        focusKey(1);offerWifiChoices();assert(!keyEdit_&&!lv_dropdown_is_open(dropdown));
        std::puts("PASS Wi-Fi matrix/IR scan activation, ready-list focus and asynchronous close");
        std::puts("PASS real dropdown manual choice/cancel and password edit via physical input");
        std::puts("PASS native mixed input: real physicalKey and modal lifecycle, 17 IR buttons, 19 matrix UART actions, F2 local separately, numeric/text/delete/cancel/commit");
    }
};
'''

checks=r'''
    void init(){
        lv_obj_t* root=lv_scr_act();lv_obj_clean(root);lv_obj_remove_style_all(root);
        lv_obj_set_style_bg_color(root,color(paper()),0);lv_obj_set_style_bg_opa(root,LV_OPA_COVER,0);
        lv_obj_set_style_text_font(root,&busa_font,0);lv_obj_clear_flag(root,LV_OBJ_FLAG_SCROLLABLE);
        body_=lv_obj_create(root);lv_obj_set_pos(body_,0,TOP);lv_obj_set_size(body_,WIDTH,HEIGHT-TOP-NAV);
        lv_obj_set_style_border_width(body_,0,0);lv_obj_set_style_radius(body_,0,0);
        lv_obj_set_style_pad_all(body_,PAD,0);lv_obj_set_style_pad_row(body_,2,0);
        lv_obj_set_flex_flow(body_,LV_FLEX_FLOW_COLUMN);lv_obj_clear_flag(body_,LV_OBJ_FLAG_SCROLLABLE);
        nav_=nullptr;resultLabel_=pageCounter_=pageStatus_=nullptr;diagReadDue_=false;controls.clear();for(auto& p:fields_)p=nullptr;for(auto& p:live_)p=nullptr;
    }
    void assertFits(lv_obj_t* o){
        lv_area_t a;lv_obj_get_coords(o,&a);
        for(auto* p=lv_obj_get_parent(o);p;p=lv_obj_get_parent(p)){
            lv_area_t b;lv_obj_get_content_coords(p,&b);
            if(a.x1<b.x1||a.y1<b.y1||a.x2>b.x2||a.y2>b.y2){
                std::fprintf(stderr,"CLIPPED mode=%d theme=%d object=[%d,%d,%d,%d] parent=[%d,%d,%d,%d]\n",calcMode_,theme_,a.x1,a.y1,a.x2,a.y2,b.x1,b.y1,b.x2,b.y2);
                std::abort();
            }
            if(p==body_)break;
        }
    }
    void labelFits(lv_obj_t* l){
        assertFits(l);const char* text=lv_label_get_text(l);auto* f=lv_obj_get_style_text_font(l,0);
        const int width=lv_obj_get_content_width(l),height=lv_obj_get_content_height(l);
        lv_point_t size;lv_txt_get_size(&size,text,f,lv_obj_get_style_text_letter_space(l,0),lv_obj_get_style_text_line_space(l,0),width,LV_TEXT_FLAG_NONE);
        if(size.y>height||std::strstr(text,"...")!=nullptr){
            std::fprintf(stderr,"TEXT CLIPPED '%s' need %dpx high, have %dpx; width %d\n",text,size.y,height,width);std::abort();
        }
    }
    void verifyHomeTemperatures(){
        init();auto* scene=plain(body_,LV_PCT(100),SCENE);
        homeTemperatures(scene);
        lv_obj_update_layout(body_);
        assert(lv_obj_get_child_cnt(scene)==4);
        lv_area_t sceneArea;lv_obj_get_coords(scene,&sceneArea);
        for(int i=0;i<4;++i){
            auto* frame=lv_obj_get_child(scene,i);
            assert(frame==homeTempFrames_[i]);assert(lv_obj_get_child_cnt(frame)==2);
            auto* name=lv_obj_get_child(frame,0);auto* reading=lv_obj_get_child(frame,1);
            assert(reading==live_[4+i]);
            assert(!strcmp(lv_label_get_text(name),i==0?"Вода":i==1?"Колонна":i==2?"Куб":"Авария"));
            lv_area_t box;lv_obj_get_coords(frame,&box);
            assert(box.x1>=sceneArea.x1 && box.x2<=sceneArea.x2 && box.y1>=sceneArea.y1 && box.y2<=sceneArea.y2);
            for(const char* value:{"—","-55,0 °C","125,0 °C","23,9 °C"}){
                lv_label_set_text(reading,value);lv_obj_update_layout(body_);
                labelFits(name);labelFits(reading);
                lv_area_t labelArea,numberArea;lv_obj_get_coords(name,&labelArea);lv_obj_get_coords(reading,&numberArea);
                assert(labelArea.y2<numberArea.y1);
                assert(labelArea.x1>=box.x1 && labelArea.x2<=box.x2);
                assert(numberArea.x1>=box.x1 && numberArea.x2<=box.x2);
                assert(numberArea.y2<=box.y2);
                if(i>=2){assert(lv_obj_get_style_text_align(name,0)==LV_TEXT_ALIGN_RIGHT);
                             assert(lv_obj_get_style_text_align(reading,0)==LV_TEXT_ALIGN_RIGHT);}
            }
        }
        std::puts("PASS approved main temperatures: four framed names/readings, no overlap, visible values");
    }
    void verifyWater(){
        init();water();
        lv_obj_update_layout(body_);
        assert(lv_obj_get_child_cnt(body_)==2);
        assert(controls.size()==2);
        lv_label_set_text(live_[0],"0,0 л/ч");lv_label_set_text(live_[1],"1234,5 л");
        lv_label_set_text(live_[3],"999,9 мл/мин");lv_label_set_text(live_[4],"Собрано: 1234,5 мл");
        lv_label_set_text(live_[6],"60,0 л/ч");lv_label_set_text(live_[7],"Время отбора: 1ч30мин");
        lv_obj_update_layout(body_);
        auto* row=lv_obj_get_child(body_,1);assertFits(row);
        assert(lv_obj_get_child_cnt(row)==2);
        for(unsigned k=0;k<2;++k){auto* card=lv_obj_get_child(row,k);assertFits(card);
            assert(lv_obj_get_height(card)==172);for(unsigned j=0;j<lv_obj_get_child_cnt(card);++j){auto* o=lv_obj_get_child(card,j);if(lv_obj_get_child_cnt(o)){assertFits(o);labelFits(lv_obj_get_child(o,0));}else labelFits(o);}}
        std::puts("PASS native water page: two monitoring cards, two reset controls, all labels fit");
    }
    void verifyGraphs(){
        for(int mode=0;mode<3;++mode){
            init();graphKind_=mode;resultLabel_=nullptr;pageStatus_=nullptr;graphUnit_=nullptr;
            for(auto& p:graphPlots_)p=nullptr;for(auto& p:graphLegend_)p=nullptr;
            graphs();verify();
            assert(controls.size()==3);
            assert(lv_obj_get_child_cnt(body_)==3);
            const int n=mode==0?4:1;
            for(int k=0;k<n;++k){
                assertFits(graphPlots_[k]);
                assert(lv_chart_get_series_next(graphPlots_[k],nullptr)==series_[k]);
                assert(!lv_chart_get_series_next(graphPlots_[k],series_[k]));
                assert(lv_obj_get_height(graphPlots_[k])==(mode==0?65:149));
                assert(lv_obj_get_style_line_width(graphPlots_[k],LV_PART_ITEMS)==(mode==0?2:3));
                assert(lv_obj_get_style_bg_color(graphPlots_[k],0).full==color(0).full);
                if(mode!=0){assert(!strcmp(lv_label_get_text(graphY_[k][0]),"10,0"));assert(!strcmp(lv_label_get_text(graphY_[k][1]),"6,7"));assert(!strcmp(lv_label_get_text(graphY_[k][2]),"3,3"));assert(!strcmp(lv_label_get_text(graphY_[k][3]),"0,0"));}
                for(int j=0;j<(mode==0?2:4);++j)labelFits(graphY_[k][j]);
                if(mode==0){lv_label_set_text(graphLegend_[k],k==3?"Авария 26,8 °C":k==0?"Вода 28,1 °C":k==1?"Колонна 26,6 °C":"Куб 30,9 °C");lv_obj_update_layout(body_);labelFits(graphLegend_[k]);
                    assert(lv_obj_get_style_text_align(graphLegend_[k],0)==LV_TEXT_ALIGN_CENTER);
                    lv_area_t title,plot;lv_obj_get_content_coords(graphLegend_[k],&title);lv_obj_get_coords(graphPlots_[k],&plot);
                    assert(abs((title.x1+title.x2)-(plot.x1+plot.x2))<=2);}
            }
            if(mode==0){
                lv_area_t a,b,c,d;lv_obj_get_coords(graphPlots_[0],&a);lv_obj_get_coords(graphPlots_[2],&b);lv_obj_get_coords(graphPlots_[1],&c);lv_obj_get_coords(graphPlots_[3],&d);
                assert(a.y1==b.y1&&c.y1==d.y1&&a.y2<c.y1&&a.x2<b.x1&&a.x1==c.x1&&b.x1==d.x1);
            }else{assert(!graphPlots_[1]);labelFits(graphUnit_);}
            assert(!pageStatus_);
            labelFits(graphNotice_);
            graphNotice("");assert(lv_obj_has_flag(graphNotice_,LV_OBJ_FLAG_HIDDEN));
            graphNotice("Нет связи");assert(!lv_obj_has_flag(graphNotice_,LV_OBJ_FLAG_HIDDEN));lv_obj_update_layout(chart_);labelFits(graphNotice_);
        }
        std::puts("PASS native LVGL graph pages, distinct series, larger plot, axis geometry, unobtrusive status and trace width");
    }
    void verifyDiagnosticViews(){
        for(int tab=-1;tab<9;++tab){
            init();diagnosticTab_=tab;diagnosticView();lv_obj_update_layout(body_);
            for(auto* c:controls){assertFits(c);labelFits(lv_obj_get_child(c,0));}
            for(unsigned i=0;i<lv_obj_get_child_cnt(body_);++i)assertFits(lv_obj_get_child(body_,i));
            if(tab<0){
                assert(controls.size()==9);const char* names[]={"Экран","Клавиатура","Реле","Датчики","Wi-Fi / Google","ESP32","Расходомер","ИК-пульт"};
                for(int i=0;i<8;++i)assert(!strcmp(lv_label_get_text(lv_obj_get_child(controls[i+1],0)),names[i]));
                lv_area_t a,b,c;lv_obj_get_coords(controls[1],&a);lv_obj_get_coords(controls[2],&b);lv_obj_get_coords(controls[3],&c);
                assert(a.y1==b.y1&&b.y1==c.y1&&a.x2<b.x1&&b.x2<c.x1);
            }else if(tab==1||tab==8){
                assert(resultLabel_&&!pageCounter_&&diagReadDue_);
                const char* keys[]={"Диагностика","Клавиатура 5×4","ИК-пульт","Начать обучение 20 клавиш","Считать и далее","Назад на шаг","Отмена"};
                const char* ir[]={"Диагностика","Клавиатура 5×4","ИК-пульт","Обучить пульт — 17 кнопок","Отменить обучение пульта"};
                assert(controls.size()==(tab==1?7u:5u));
                for(unsigned i=0;i<controls.size();++i)assert(!strcmp(lv_label_get_text(lv_obj_get_child(controls[i],0)),tab==1?keys[i]:ir[i]));
                const String response="ИК-пульт: Обучение 4/17\nСледующая кнопка: 5\nPCF8575: Найден\nСостояние: Сохранена\nСледующая клавиша: —\nКонтакты: P0-P1\nКлавиатура: Готова\nPCF: 0x20\nИК-пульт\nСостояние: Обучение 4/17\nСледующая кнопка: 5\nПульт: Нажмите 5\n";
                const String expected=tab==1?"Состояние: Сохранена\nСледующая клавиша: —\nPCF8575: Найден · Контакты: P0-P1\nКлавиатура: Готова":"Состояние: Обучение 4/17\nСледующая кнопка: 5\nПульт: Нажмите 5\n";
                const String summary=learningSummary(response,tab==8);assert(summary==expected);
                assert(learningSummary("Нет связи",tab==8)=="Нет связи");
                lv_label_set_text(resultLabel_,summary.c_str());lv_obj_update_layout(body_);labelFits(resultLabel_);assertFits(pageStatus_);
            }else{
                assert(resultLabel_&&pageCounter_&&diagReadDue_);
                String sample;for(unsigned i=0;i<pageLines_;++i){if(i)sample+='\n';sample+="Диагностика: 12345";}
                lv_label_set_text(resultLabel_,sample.c_str());lv_obj_update_layout(body_);labelFits(resultLabel_);
                assertFits(pageStatus_);assertFits(pageCounter_);
                assert(controls.size()==(tab==0?6u:tab==5||tab==7?4u:3u));
            }
        }
        std::puts("PASS separate keyboard/IR tabs, diagnostic report, no learning pagination and native geometry in active theme");
    }
    void verifyWifiStyle(){
        init();settingsHeader("Wi-Fi");wifiNetworkRow();lv_obj_update_layout(body_);
        assert(controls.size()==2);lv_area_t a,b;lv_obj_get_coords(controls[0],&a);lv_obj_get_coords(controls[1],&b);
        assert(a.x1==b.x1&&a.x2==b.x2&&a.y2-a.y1==b.y2-b.y1);
        for(auto* c:controls){assertFits(c);labelFits(lv_obj_get_child(c,0));assert(lv_obj_get_style_border_width(c,0)==1&&lv_obj_get_style_radius(c,0)==6);}
        auto* dropdown=lv_dropdown_create(body_);lv_obj_set_size(dropdown,LV_PCT(100),26);styleWifiDropdown(dropdown);
        lv_dropdown_set_options(dropdown,"Выберите сеть\nTest network");lv_dropdown_open(dropdown);auto* list=lv_dropdown_get_list(dropdown);assert(list);styleWifiList(list);
        assert(lv_obj_get_style_bg_color(list,LV_PART_MAIN).full==color(paper()).full);
        assert(lv_obj_get_style_bg_opa(list,LV_PART_MAIN)==LV_OPA_COVER);
        assert(lv_obj_get_style_text_color(list,LV_PART_MAIN).full==color(ink()).full);
        assert(lv_obj_get_style_text_font(list,LV_PART_MAIN)==&busa_font);
        assert(lv_obj_get_style_border_width(list,LV_PART_MAIN)==1&&lv_obj_get_style_radius(list,LV_PART_MAIN)==6);
        lv_dropdown_close(dropdown);
        std::puts("PASS Wi-Fi list theme and equal right-aligned frames");
    }
    void verifyHeader(){
        init();auto* root=lv_scr_act();buildHeader(root);lv_obj_update_layout(root);
        auto* top=lv_obj_get_child(root,lv_obj_get_child_cnt(root)-1);
        auto* frame=lv_obj_get_child(top,0);
        assert(lv_obj_get_child_cnt(top)==8);
        assert(lv_obj_get_style_border_width(frame,0)==1);
        assert(lv_obj_get_style_radius(frame,0)==6);
        assert(lv_obj_get_style_bg_color(frame,0).full==color(theme_==2?0x09243c:surface()).full);
        assert(lv_obj_get_style_border_color(frame,0).full==color(theme_==2?0x267d9e:line()).full);
        lv_area_t bounds;lv_obj_get_coords(frame,&bounds);
        assert(bounds.x1==2&&bounds.x2==477&&bounds.y1==1&&bounds.y2==28);
        lv_label_set_text(clock_,"30.11.2026 22:39");lv_obj_update_layout(root);
        for(unsigned i=1;i<8;++i){
            auto* item=lv_obj_get_child(top,i);lv_area_t a;lv_obj_get_coords(item,&a);
            assert(a.x1>bounds.x1&&a.x2<bounds.x2&&a.y1>bounds.y1&&a.y2<bounds.y2);
            if(i==3||i==4)labelFits(item);
            if(i>=5){assert(lv_obj_get_parent(statusDots_[i-5])==item);labelFits(lv_obj_get_child(item,1));}
        }
        std::puts("PASS framed header: title, clock, dividers and three status indicators inside 480x30");
    }
    void verifyNavigation(){
        init();buildNavigation(lv_scr_act());lv_obj_update_layout(nav_);
        for(int i=0;i<6;++i){
            auto* b=navButtons_[i];auto* l=lv_obj_get_child(b,0);auto* im=lv_obj_get_child(b,1);
            assertFits(b);labelFits(l);assertFits(im);assert(lv_txt_get_width(lv_label_get_text(l),strlen(lv_label_get_text(l)),lv_obj_get_style_text_font(l,0),0,LV_TEXT_FLAG_NONE)<=lv_obj_get_content_width(l));
            selected(b,true);assert(lv_obj_get_style_bg_color(b,0).full==color(0x16763e).full);
            selected(b,false);focusStyle(b,0);lv_obj_add_state(b,LV_STATE_USER_1);
            // Check the actual color at the first animation/render cycle, not before LVGL processes transitions.
            lv_anim_refr_now();
            assert(lv_obj_get_style_outline_color(b,0).full==color(0x53d486).full);
            assert(lv_obj_get_style_bg_color(b,0).full==color(theme_==0?0xcbeed7:0x16763e).full);
            lv_obj_clear_state(b,LV_STATE_USER_1);
            lv_anim_refr_now();assert(lv_obj_get_style_bg_color(b,0).full==color(theme_==2?0x153b4b:surface()).full);
            assert(lv_obj_get_width(im)==20&&lv_obj_get_height(im)==20);
            assert(lv_img_get_zoom(im)==LV_IMG_ZOOM_NONE);
            lv_area_t x,y,z;lv_obj_get_coords(im,&x);lv_obj_get_coords(l,&y);lv_obj_get_coords(b,&z);
            assert(y.y1>x.y2);
            assert(abs((x.x1+x.x2)-(z.x1+z.x2))<=2);
            if(i){lv_area_t prev;lv_obj_get_coords(navButtons_[i-1],&prev);assert(z.x1-prev.x2>=4);}
        }
        std::puts("PASS native navigation: six equal controls, square images, text separation and gaps");
    }
    void verifyKeyboard(){
        init();buildTouchModal(lv_scr_act());lv_obj_clear_flag(touchModal_,LV_OBJ_FLAG_HIDDEN);
        lv_obj_update_layout(touchModal_);
        for(unsigned m=0;m<4;++m){
            auto mode=lv_keyboard_mode_t(m);
            lv_keyboard_set_mode(keyboard_,mode);
            const auto* f=mode==LV_KEYBOARD_MODE_NUMBER?&busa_font_value:&busa_font;
            lv_obj_set_style_text_font(keyboard_,f,LV_PART_ITEMS);
            lv_obj_update_layout(keyboard_);
            auto* matrix=reinterpret_cast<lv_btnmatrix_t*>(keyboard_);
            assert(matrix->btn_cnt>0);
            for(unsigned i=0;i<matrix->btn_cnt;++i){
                const char* key=lv_btnmatrix_get_btn_text(keyboard_,i);assert(key);
                uint32_t at=0;while(key[at]){uint32_t cp=_lv_txt_encoded_next(key,&at);lv_font_glyph_dsc_t d;assert(lv_font_get_glyph_dsc(f,&d,cp,0));}
                const auto& a=matrix->button_areas[i];
                assert(lv_txt_get_width(key,strlen(key),f,0,LV_TEXT_FLAG_NONE)<=a.x2-a.x1+1);
                assert(lv_font_get_line_height(f)<=a.y2-a.y1+1);
            }
        }
        lv_keyboard_set_mode(keyboard_,LV_KEYBOARD_MODE_NUMBER);
        lv_textarea_set_accepted_chars(touchEditor_,"0123456789.-,");
        lv_textarea_set_text(touchEditor_,"");
        for(auto* k:{"4","0",",","5",","})busa_touch_keys::apply(keyboard_,touchEditor_,k);
        assert(!strcmp(lv_textarea_get_text(touchEditor_),"40,5"));
        busa_touch_keys::apply(keyboard_,touchEditor_,"+/-");assert(!strcmp(lv_textarea_get_text(touchEditor_),"-40,5"));
        busa_touch_keys::apply(keyboard_,touchEditor_,"+/-");assert(!strcmp(lv_textarea_get_text(touchEditor_),"40,5"));
        busa_touch_keys::apply(keyboard_,touchEditor_,"Удалить");assert(!strcmp(lv_textarea_get_text(touchEditor_),"40,"));
        busa_touch_keys::apply(keyboard_,touchEditor_,"Очистить");assert(!strlen(lv_textarea_get_text(touchEditor_)));
        lv_textarea_set_accepted_chars(touchEditor_,nullptr);lv_keyboard_set_mode(keyboard_,LV_KEYBOARD_MODE_TEXT_LOWER);
        for(auto* k:{"a","ABC","B","123","@","Пробел","7"})busa_touch_keys::apply(keyboard_,touchEditor_,k);
        assert(!strcmp(lv_textarea_get_text(touchEditor_),"aB@ 7"));
        assert(lv_obj_get_height(touchModal_)==HEIGHT-TOP);
        assert(lv_obj_get_height(touchEditor_)==36);
        std::puts("PASS modal keyboard: all modes, glyph coverage, key bounds, decimal, sign, deletion and text");
    }
    void verify(){
        lv_obj_update_layout(body_);
        for(auto* o:controls){
            assertFits(o);
            if(lv_obj_check_type(o,&lv_textarea_class)){
                auto* box=lv_obj_get_parent(o);auto* caption=lv_obj_get_child(box,0);labelFits(caption);
                const char* title=lv_label_get_text(caption);auto* f=lv_obj_get_style_text_font(caption,0);
                assert(lv_txt_get_width(title,strlen(title),f,0,LV_TEXT_FLAG_NONE)<=lv_obj_get_content_width(caption));
                assert(lv_obj_get_height(o)==24);
                assert(lv_obj_get_content_height(o)>=lv_font_get_line_height(lv_obj_get_style_text_font(o,0)));
            }else labelFits(lv_obj_get_child(o,0));
        }
        if(resultLabel_)labelFits(resultLabel_);
    }
};
constexpr uint32_t UiTest::colors_[4];
static lv_color_t pixels[WIDTH*24];
static lv_disp_draw_buf_t buf;
static lv_disp_drv_t drv;
static lv_color_t frame[WIDTH*HEIGHT];
static void flush(lv_disp_drv_t* d,const lv_area_t* a,lv_color_t* p){
    for(int y=a->y1;y<=a->y2;++y){
        memcpy(frame+y*WIDTH+a->x1,p,(a->x2-a->x1+1)*sizeof(lv_color_t));
        p+=a->x2-a->x1+1;
    }
    lv_disp_flush_ready(d);
}
int main(){
    lv_init();lv_disp_draw_buf_init(&buf,pixels,nullptr,WIDTH*24);lv_disp_drv_init(&drv);
    drv.hor_res=WIDTH;drv.ver_res=HEIGHT;drv.draw_buf=&buf;drv.flush_cb=flush;assert(lv_disp_drv_register(&drv));
    InputTest input;input.verify();
    UiTest ui;
    ui.theme_=2;ui.init();
    auto* sample=ui.panel(ui.body_,220,90);
    lv_obj_update_layout(ui.body_);lv_area_t area;lv_obj_get_coords(sample,&area);
    lv_refr_now(nullptr);
    assert(frame[(area.y1+12)*WIDTH+area.x1+20].full!=frame[(area.y2-12)*WIDTH+area.x1+20].full);
    for(int y=area.y1+10;y<=area.y2-10;++y)
        for(int x=area.x1+10;x<=area.x2-10;++x)
            assert(frame[y*WIDTH+x].full==frame[y*WIDTH+area.x1+10].full);
    std::puts("PASS rendered vertical gradient: uniform horizontal rows, different end colors, no checkerboard");
    for(int theme=0;theme<3;++theme){ui.theme_=theme;
        for(int mode=0;mode<4;++mode){ui.calcMode_=mode;ui.init();ui.calculator();ui.verify();
            {lv_area_t a,b,c,d;lv_obj_get_coords(ui.controls[0],&a);lv_obj_get_coords(ui.controls[1],&b);lv_obj_get_coords(ui.controls[2],&c);lv_obj_get_coords(ui.controls[3],&d);assert(a.y1==b.y1&&c.y1==d.y1&&a.y2<c.y1&&a.x1==c.x1&&b.x1==d.x1);}
            if(mode==2){lv_label_set_text(ui.resultLabel_,"Абсолютный спирт: 100,00 л АС   Головы: 10,00 л АС\nХвосты: 10,00 л АС   Выход продукта: 100,00 л");lv_obj_update_layout(ui.body_);ui.labelFits(ui.resultLabel_);}}
        ui.calcMode_=3;ui.geometryExpanded_=false;ui.init();ui.calculator();ui.verify();
        assert(!ui.fields_[0]&&!ui.fields_[1]&&ui.fields_[2]);
        ui.geometryExpanded_=true;ui.init();ui.calculator();ui.verify();
        assert(ui.fields_[0]&&ui.fields_[1]&&ui.fields_[2]);
        ui.init();ui.resultLabel_=nullptr;ui.temperatures();ui.verify();ui.verifyKeyboard();ui.verifyNavigation();ui.verifyHeader();ui.verifyWifiStyle();ui.verifyDiagnosticViews();ui.verifyHomeTemperatures();ui.verifyWater();ui.verifyGraphs();
    }
    ui.theme_=1;assert(ui.paper()==0x080808&&ui.surface()==0x202020);
    ui.theme_=2;assert(ui.paper()==0x001125&&ui.surface()==0x0d2430);
    ui.theme_=0;assert(ui.paper()==0xf0f6f8&&ui.surface()==0xffffff);
    std::puts("PASS native LVGL: production calculator and temperature controls, text and font bounds in all three themes");
}
'''
if len(sys.argv)!=2: raise SystemExit('usage: test_guition_lvgl_layout.py /path/to/lvgl')
lvgl=Path(sys.argv[1]).resolve()
assert (lvgl/'lvgl.h').is_file(),lvgl
sources=sorted((lvgl/'src').rglob('*.c'))+[sketch/f'{name}.c' for name in ('busa_font','busa_font_small','busa_font_value','busa_font_nav','busa_font_nav_fit')]
flags=['-DLV_CONF_SKIP','-DLV_MEM_SIZE=98304','-DLV_DITHER_GRADIENT=0','-I'+str(lvgl),'-I'+str(lvgl/'src'),'-I'+str(sketch),'-I'+str(root/'firmware/common/src'),'-I'+str(root/'firmware/BUSA_1M_WIFI_3v_GOOGLE'),'-I'+str(lvgl.parent/'ArduinoJson'/'src')]
with tempfile.TemporaryDirectory() as tmp:
    tmp=Path(tmp);cpp=tmp/'layout.cpp';cpp.write_text(prelude+helpers+widgets+between('    void homeTemperatures(', '    void home(){')+status+calc+between('    void graphAxes(', '    void requestGraph(){')+between('    void navIcon(', '    static String text(')+between('    void buildTouchModal(', '    void build(){')+between('    void pagedResult(', '    static constexpr int settingsRightWidth')+between('    static constexpr int settingsRightWidth', '    void settings(){')+checks.replace('int main(){',input_harness+'\nint main(){'))
    def compile_one(item):
        i,s=item;o=tmp/f'{i}.o';subprocess.run(['gcc','-std=gnu99','-O0',*flags,'-c',str(s),'-o',str(o)],check=True);return str(o)
    with ThreadPoolExecutor(max_workers=2) as pool: objects=list(pool.map(compile_one,enumerate(sources)))
    exe=tmp/'layout';subprocess.run(['g++','-std=c++11','-O0',*flags,str(cpp),*objects,'-lm','-o',str(exe)],check=True);subprocess.run([str(exe)],check=True)
