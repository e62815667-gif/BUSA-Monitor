#pragma once
#include <lvgl.h>
#include <Preferences.h>
#include <initializer_list>
#include <string>
#include <BUSA_KeyEvents.h>
#include <BUSA_Presentation.h>
#include "BUSA_GuitionHardware.h"
#include "BUSA_DisplaySession.h"
#include "BUSA_TouchCalibration.h"
#include "BUSA_Calculator.h"
#include "BUSA_DisplayAsset.h"
#include "BUSA_FocusOrder.h"
#include "BUSA_TouchKeys.h"
#include "BUSA_NavIcons.h"
#include "BUSA_GraphView.h"
LV_FONT_DECLARE(busa_font);
LV_FONT_DECLARE(busa_font_small);
LV_FONT_DECLARE(busa_font_value);
LV_FONT_DECLARE(busa_font_nav);
LV_FONT_DECLARE(busa_font_nav_fit);
namespace busa_guition {
class Interface {
public:
    Interface(Hardware& hw,DisplaySession& session):hw_(hw),session_(session){}
    bool begin(){
        if(!hw_.lcdReady()){Serial.println("[BOOT] LVGL SKIP LCD/CANVAS");return false;}
        lv_init();
        Serial.println("[BOOT] LVGL INIT OK");
        static_assert(LV_COLOR_DEPTH==16 && LV_COLOR_16_SWAP==0,"Native RGB565 required");
        unsigned rows=48;lv_color_t* pixels=nullptr;
        if(canReserveGraphics(ESP.getPsramSize(),ESP.getFreePsram(),WIDTH*rows*sizeof(lv_color_t)+BUSA_ASSET_SIZE))
            pixels=static_cast<lv_color_t*>(heap_caps_malloc(WIDTH*rows*sizeof(lv_color_t),MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
        if(!pixels){rows=24;pixels=static_cast<lv_color_t*>(heap_caps_malloc(WIDTH*rows*sizeof(lv_color_t),MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));}
        if(!pixels){Serial.println("[BOOT] LVGL BUFFER FAIL");return false;}
        lv_disp_draw_buf_init(&drawBuffer_,pixels,nullptr,WIDTH*rows);
        lv_disp_drv_init(&driver_);driver_.hor_res=WIDTH;driver_.ver_res=HEIGHT;driver_.draw_buf=&drawBuffer_;
        driver_.flush_cb=flush;driver_.user_data=this;driver_.antialiasing=1;
        auto* display=lv_disp_drv_register(&driver_);
        if(!display){Serial.println("[BOOT] LVGL DISPLAY FAIL");return false;}
        lv_timer_set_period(display->refr_timer,25);
        Serial.println("[BOOT] LVGL DISPLAY OK");
        lv_indev_drv_init(&input_);input_.type=LV_INDEV_TYPE_POINTER;input_.read_cb=readTouch;input_.user_data=this;
        if(!lv_indev_drv_register(&input_)||!input_.read_timer){Serial.println("[BOOT] LVGL INPUT FAIL");return false;}
        Serial.println("[BOOT] LVGL INPUT OK");
        lv_timer_set_period(input_.read_timer,busa_touch::readPeriodMs);
        prefs_.begin("busa-touch",false);
        calibrationValid_=prefs_.getBytesLength("affineC0")==sizeof(transform_)&&prefs_.getBytes("affineC0",&transform_,sizeof(transform_))==sizeof(transform_)&&validTransform();
        theme_=prefs_.getUChar("theme",2);if(theme_>2)theme_=2;
        if(canReserveGraphics(ESP.getPsramSize(),ESP.getFreePsram(),BUSA_ASSET_SIZE))asset_=static_cast<uint8_t*>(heap_caps_malloc(BUSA_ASSET_SIZE,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
        if(asset_){
            if(!hw_.readAsset("/busa/rig.rgb565a",asset_,BUSA_ASSET_SIZE))memcpy(asset_,BUSA_ASSET,BUSA_ASSET_SIZE);
            else if(memcmp(asset_,BUSA_ASSET,BUSA_ASSET_SIZE)!=0){hw_.invalidAsset();memcpy(asset_,BUSA_ASSET,BUSA_ASSET_SIZE);}
        }
        art_.header.always_zero=0;art_.header.cf=LV_IMG_CF_TRUE_COLOR_ALPHA;
        art_.header.w=BUSA_ASSET_W;art_.header.h=BUSA_ASSET_H;art_.data_size=BUSA_ASSET_SIZE;art_.data=asset_?asset_:BUSA_ASSET;
        lastTick_=millis();
        Serial.println("[BOOT] LVGL SCREEN BEGIN");
        if(calibrationValid_)build();else startCalibration();
        Serial.println("[BOOT] LVGL SCREEN OK");
        hw_.backlight(true);return true;
    }
    void poll(){
        const uint32_t now=millis();lv_tick_inc(now-lastTick_);lastTick_=now;
        if(calibrating_)calibrationPoll();
        if(testOverlay_&&int32_t(now-testUntil_)>=0){lv_obj_del(testOverlay_);testOverlay_=nullptr;}
        if(!session_.connected()){if(diagQueuedAction_)set(pageStatus_,"Команда не отправлена: нет связи");diagQueuedAction_=0;scanPending_=false;volumeResetPending_=0;keyCursor_.reset();if(touchTarget_)hideKeyboard();if(displaySleeping_){hw_.backlight(true);displaySleeping_=false;}if(keyEdit_||keyConfirm_>=0)cancelKeyEdit(true);}
        int code;String body;
        if(session_.takeApiResult(code,body)){waiting_=false;handleResult(code,body);}
        if(!calibrating_){
            if(revision_!=session_.snapshotRevision()||wasConnected_!=session_.connected()){
                revision_=session_.snapshotRevision();wasConnected_=session_.connected();
                if(!themeSynced_&&session_.connected()&&!waiting_&&!keyEdit_&&!touchTarget_&&!calcNotes_&&!testOverlay_&&page_==0){
                    auto mode=session_.snapshot()["tft_theme_mode"];
                    if(mode.is<uint8_t>()&&mode.as<uint8_t>()<=2){themeSynced_=true;if(mode.as<uint8_t>()!=theme_){theme_=mode.as<uint8_t>();prefs_.putUChar("theme",theme_);build();}}
                }
                consumeKeys(now);refresh();
            }
            if(page_==0&&now-lastAnimation_>=33){lastAnimation_=now;animate(now);}
            if(page_==3&&!waiting_&&session_.connected()&&(graphDirty_||now-lastGraph_>=2000))requestGraph();
            if(scanPending_&&!waiting_&&now-lastScan_>=1200&&page_==5&&sub_==1){lastScan_=now;send(ApiRoute::wifiScan,{});}
            // A user command waiting behind a read is independent of that read's result.
            // Send it once before issuing another background diagnostics request.
            if(page_==5&&sub_==6&&diagnosticTab_>=0&&!waiting_&&diagQueuedAction_&&session_.connected()){
                const int queued=diagQueuedAction_;diagQueuedAction_=0;action(queued);
            }
            if(page_==5&&sub_==6&&diagnosticTab_>=0&&!waiting_&&!displaySleeping_&&!testOverlay_&&session_.connected()&&
                (diagReadDue_||((diagnosticTab_<7||diagnosticTab_==8)&&uint32_t(now-lastDiagRead_)>=2000))){
                diagReadDue_=false;lastDiagRead_=now;send(Route::diagnostics,{{"tab",String(diagnosticTab_==8?1:diagnosticTab_)}});
            }
        }
        lv_timer_handler();
    }
private:
    using Route=ApiRoute;
    struct Arg {String key,value;};
    static constexpr uint32_t colors_[4]={0x38bdf8,0x53d486,0xf4c84a,0xff6473};
    static const char* sensor(uint8_t i){static const char* names[]={"Вода","Колонна","Куб","Верх колонны"};return names[i];}
    static lv_color_t color(uint32_t c){return lv_color_hex(c);}
    uint32_t ink()const{return theme_==0?0x19384b:theme_==1?0xeeeeee:0xe6f2f7;}
    uint32_t paper()const{return theme_==0?0xf0f6f8:theme_==1?0x080808:0x001125;}
    uint32_t surface()const{return theme_==0?0xffffff:theme_==1?0x202020:0x0d2430;}
    uint32_t line()const{return theme_==0?0xb6d2df:theme_==1?0x454545:0x4d8b9e;}
    uint32_t accent()const{return theme_==0?0x007bb3:theme_==1?0xaaaaaa:0x009fde;}
    static constexpr uint32_t selectionColor(){return 0x16763e;}
    static constexpr uint32_t selectionEdge(){return 0x53d486;}
    uint32_t muted()const{return theme_==0?0x536e7f:theme_==1?0xb0b0b0:0x9cb4c2;}
    void glass(lv_obj_t* o,bool active=false){
        if(theme_!=2){lv_obj_set_style_bg_grad_dir(o,LV_GRAD_DIR_NONE,0);return;}
        if(!active)lv_obj_set_style_bg_color(o,color(0x153b4b),0);
        lv_obj_set_style_bg_grad_color(o,color(active?0x0e502d:0x081822),0);
        lv_obj_set_style_bg_grad_dir(o,LV_GRAD_DIR_VER,0);
    }
    static constexpr int TOP=30, NAV=44, PAD=3, GAP=3, SCENE=192;
    static_assert(TOP+NAV+2*PAD+SCENE==272,"Home must fit native display");
    static void flush(lv_disp_drv_t* d,const lv_area_t* a,lv_color_t* p){
        auto* self=static_cast<Interface*>(d->user_data);
        if(!self->frameOpen_){self->frameStart_=millis();self->frameOpen_=true;}
        self->hw_.panel().draw16bitRGBBitmap(a->x1,a->y1,reinterpret_cast<uint16_t*>(p),a->x2-a->x1+1,a->y2-a->y1+1);
        self->hw_.noteDirtyRows(a->y1,a->y2);
        if(lv_disp_flush_is_last(d)){self->hw_.present();self->hw_.frameComplete(self->frameStart_);self->frameOpen_=false;}
        lv_disp_flush_ready(d);
    }
    static void readTouch(lv_indev_drv_t* d,lv_indev_data_t* data){
        auto* self=static_cast<Interface*>(d->user_data);TS_Point raw;
        data->state=LV_INDEV_STATE_REL;
        if(self->calibrating_||self->displaySleeping_||!self->calibrationValid_||!self->hw_.readRawTouch(raw))return;
        auto p=busa_touch::apply(self->transform_,{raw.x,raw.y});
        data->point.x=constrain(p.x,0,WIDTH-1);data->point.y=constrain(p.y,0,HEIGHT-1);data->state=LV_INDEV_STATE_PR;
    }
    bool validTransform()const{
        const auto& t=transform_;
        return std::isfinite(t.a)&&std::isfinite(t.b)&&std::isfinite(t.c)&&std::isfinite(t.d)&&std::isfinite(t.e)&&std::isfinite(t.f)&&
          fabs(t.a)<2&&fabs(t.b)<2&&fabs(t.d)<2&&fabs(t.e)<2&&fabs(t.c)<10000&&fabs(t.f)<10000&&fabs(t.a*t.e-t.b*t.d)>0.0001;
    }
    void rootStyle(lv_obj_t* o){lv_obj_set_style_bg_color(o,color(paper()),0);lv_obj_set_style_bg_opa(o,LV_OPA_COVER,0);lv_obj_set_style_text_color(o,color(ink()),0);lv_obj_set_style_text_font(o,&busa_font,0);}
    void startCalibration(){
        cancelKeyEdit(false);keyCount_=0;keyFocus_=-1;keyCursor_.reset();
        calibrating_=true;calibrationValid_=false;calIndex_=0;held_=false;awaitRelease_=true;calSamples_=0;sumX_=sumY_=0;
        lastCalibrationRead_=millis()-busa_touch::readPeriodMs;
        auto* root=lv_scr_act();hideKeyboard();calcNotes_=nullptr;touchModal_=nullptr;touchTitle_=nullptr;keyboard_=nullptr;touchEditor_=nullptr;touchTarget_=nullptr;lv_obj_clean(root);rootStyle(root);
        auto* msg=lv_label_create(root);lv_label_set_text(msg,"Калибровка: нажмите и отпустите метку");lv_obj_align(msg,LV_ALIGN_CENTER,0,0);
        calMark_=lv_obj_create(root);lv_obj_remove_style_all(calMark_);lv_obj_set_size(calMark_,18,18);
        lv_obj_set_style_radius(calMark_,LV_RADIUS_CIRCLE,0);lv_obj_set_style_bg_color(calMark_,color(0x2087ed),0);lv_obj_set_style_bg_opa(calMark_,LV_OPA_COVER,0);placeMark();
    }
    busa_touch::Point target()const{static const busa_touch::Point p[]={{20,20},{460,20},{20,252},{460,252}};return p[calIndex_];}
    void placeMark(){auto p=target();lv_obj_set_pos(calMark_,p.x-9,p.y-9);}
    void calibrationPoll(){
        if(!busa_touch::sampleDue(millis(),lastCalibrationRead_))return;
        TS_Point p;bool down=hw_.readRawTouch(p);
        if(awaitRelease_){if(!down)awaitRelease_=false;return;}
        if(down){
            if(!held_){held_=true;calSamples_=0;sumX_=sumY_=0;}
            if(calSamples_<32){sumX_+=p.x;sumY_+=p.y;++calSamples_;}
            return;
        }
        if(!held_)return;
        held_=false;if(calSamples_<3){calSamples_=0;return;}
        busa_touch::Point value{sumX_/calSamples_,sumY_/calSamples_};calSamples_=0;
        if(calIndex_<3){raw_[calIndex_]=value;screen_[calIndex_]=target();++calIndex_;placeMark();return;}
        if(!busa_touch::fit(raw_,screen_,transform_)||!validTransform()){startCalibration();return;}
        const auto fitted=busa_touch::apply(transform_,value),expected=target();
        if(abs(fitted.x-expected.x)>18||abs(fitted.y-expected.y)>18){startCalibration();return;}
        calibrationValid_=prefs_.putBytes("affineC0",&transform_,sizeof(transform_))==sizeof(transform_);
        if(!calibrationValid_){startCalibration();return;}
        calibrating_=false;build();
    }
    static void event(lv_event_t* e){
        auto* self=static_cast<Interface*>(lv_event_get_user_data(e));
        auto* o=lv_event_get_target(e);int id=int(reinterpret_cast<intptr_t>(lv_obj_get_user_data(o)));
        self->activateButton(o,id);
    }
    static void textFocus(lv_event_t* e){
        auto* self=static_cast<Interface*>(lv_event_get_user_data(e));auto* ta=lv_event_get_target(e);
        if(self->waiting_&&self->page_==4&&self->calcMode_==3)return;
        self->cancelKeyEdit(false);self->hideKeyboard();self->focusObject(ta);
        lv_textarea_set_accepted_chars(self->touchEditor_,lv_textarea_get_accepted_chars(ta));
        lv_textarea_set_max_length(self->touchEditor_,lv_textarea_get_max_length(ta));
        lv_textarea_set_password_mode(self->touchEditor_,lv_textarea_get_password_mode(ta));
        lv_textarea_set_password_show_time(self->touchEditor_,0);
        lv_textarea_set_text(self->touchEditor_,lv_textarea_get_text(ta));
        self->touchTarget_=ta;self->tapMode_=0;self->lastTapKey_=-1;
        auto* caption=lv_obj_get_child(lv_obj_get_parent(ta),0);
        lv_label_set_text(self->touchTitle_,lv_label_get_text(caption));
        lv_textarea_set_cursor_pos(self->touchEditor_,LV_TEXTAREA_CURSOR_LAST);
        lv_keyboard_set_textarea(self->keyboard_,self->touchEditor_);
        const bool numeric=lv_textarea_get_accepted_chars(ta)!=nullptr;
        lv_keyboard_set_mode(self->keyboard_,numeric?LV_KEYBOARD_MODE_NUMBER:LV_KEYBOARD_MODE_TEXT_LOWER);
        lv_obj_set_style_text_font(self->keyboard_,numeric?&busa_font_value:&busa_font,LV_PART_ITEMS);
        lv_obj_clear_flag(self->touchModal_,LV_OBJ_FLAG_HIDDEN);lv_obj_move_foreground(self->touchModal_);
    }
    static void keyboardEvent(lv_event_t* e){
        auto* self=static_cast<Interface*>(lv_event_get_user_data(e));
        if(!self->touchTarget_)return;
        const auto id=lv_btnmatrix_get_selected_btn(self->keyboard_);
        if(id==LV_BTNMATRIX_BTN_NONE)return;
        const char* key=lv_btnmatrix_get_btn_text(self->keyboard_,id);
        self->lastTapKey_=-1;
        busa_touch_keys::apply(self->keyboard_,self->touchEditor_,key);
        if(busa_touch_keys::same(key,"ABC"))self->tapMode_=1;
        else if(busa_touch_keys::same(key,"abc"))self->tapMode_=0;
        else if(busa_touch_keys::same(key,"123"))self->tapMode_=2;
    }
    void touchFinish(bool accept){
        if(!touchTarget_)return;
        if(accept)lv_textarea_set_text(touchTarget_,lv_textarea_get_text(touchEditor_));
        hideKeyboard();
        if(accept&&page_==4)calculate(false);
    }
    void hideKeyboard(){
        if(!keyboard_)return;touchTarget_=nullptr;lastTapKey_=-1;lv_keyboard_set_textarea(keyboard_,nullptr);
        lv_obj_add_flag(touchModal_,LV_OBJ_FLAG_HIDDEN);lv_textarea_set_text(touchEditor_,"");
    }
    lv_obj_t* label(lv_obj_t* parent,const char* text){
        auto* o=lv_label_create(parent);lv_obj_set_style_text_font(o,&busa_font,0);lv_obj_set_style_text_color(o,color(ink()),0);lv_label_set_text(o,text);return o;
    }
    lv_obj_t* smallLabel(lv_obj_t* parent,const char* text){
        auto* o=label(parent,text);lv_obj_set_style_text_font(o,&busa_font_small,0);lv_obj_set_style_text_letter_space(o,0,0);lv_obj_set_style_text_line_space(o,0,0);return o;
    }
    lv_obj_t* plain(lv_obj_t* parent,int w,int h){
        auto* o=lv_obj_create(parent);lv_obj_remove_style_all(o);lv_obj_set_size(o,w,h);
        lv_obj_clear_flag(o,LV_OBJ_FLAG_SCROLLABLE);return o;
    }
    lv_obj_t* at(lv_obj_t* parent,const char* text,int x,int y,const lv_font_t* font=&busa_font){
        auto* o=label(parent,text);lv_obj_set_style_text_font(o,font,0);lv_obj_set_pos(o,x,y);return o;
    }
    lv_obj_t* button(lv_obj_t* parent,const char* text,int id,int width=LV_PCT(100),bool keyboardFocus=true){
        auto* o=lv_btn_create(parent);lv_obj_set_size(o,width,26);lv_obj_set_style_radius(o,6,0);
        lv_obj_set_style_bg_color(o,color(surface()),0);lv_obj_set_style_bg_opa(o,LV_OPA_COVER,0);glass(o);
        lv_obj_set_style_shadow_width(o,0,0);lv_obj_set_style_border_width(o,1,0);
        lv_obj_set_style_border_color(o,color(line()),0);lv_obj_set_style_pad_all(o,1,0);
        lv_obj_clear_flag(o,LV_OBJ_FLAG_SCROLLABLE);
        auto* l=label(o,text);lv_obj_set_style_text_color(l,color(ink()),0);
        lv_obj_set_width(l,LV_PCT(100));lv_label_set_long_mode(l,LV_LABEL_LONG_DOT);
        if(width>0&&width<=WIDTH&&lv_txt_get_width(text,strlen(text),&busa_font,0,LV_TEXT_FLAG_NONE)>width-6)lv_obj_set_style_text_font(l,&busa_font_small,0);
        lv_obj_set_style_text_align(l,LV_TEXT_ALIGN_CENTER,0);lv_obj_center(l);
        lv_obj_set_user_data(o,reinterpret_cast<void*>(intptr_t(id)));lv_obj_add_event_cb(o,event,LV_EVENT_CLICKED,this);if(parent!=nav_&&keyboardFocus)registerKey(o,0,id);return o;
    }
    void setBg(lv_obj_t* o,uint32_t c){if(lv_obj_get_style_bg_color(o,0).full!=color(c).full)lv_obj_set_style_bg_color(o,color(c),0);}
    void setInk(lv_obj_t* o,uint32_t c){if(lv_obj_get_style_text_color(o,0).full!=color(c).full)lv_obj_set_style_text_color(o,color(c),0);}
    void selected(lv_obj_t* o,bool on){
        lv_obj_set_style_bg_color(o,color(on?selectionColor():surface()),0);glass(o,on);
        lv_obj_set_style_border_color(o,color(on?selectionEdge():line()),0);
        lv_obj_set_style_text_color(lv_obj_get_child(o,0),color(on?0xffffff:ink()),0);
    }
    void currentMode(lv_obj_t* o,bool on){
        if(on)lv_obj_set_style_border_color(o,color(muted()),0);
    }
    void syncNavFocus(){
        for(int i=0;i<6;++i)if(navButtons_[i])selected(navButtons_[i],!sectionEntered_&&i==page_);
    }
    void focusStyle(lv_obj_t* o,uint8_t type){
        // LVGL 8.4 reads every transition descriptor, so nullptr is invalid.
        // Override the default theme's animated properties with a zero-duration transition.
        static const lv_style_prop_t props[]={LV_STYLE_BG_OPA,LV_STYLE_BG_COLOR,LV_STYLE_TRANSFORM_WIDTH,LV_STYLE_TRANSFORM_HEIGHT,LV_STYLE_TRANSLATE_Y,LV_STYLE_TRANSLATE_X,LV_STYLE_TRANSFORM_ZOOM,LV_STYLE_TRANSFORM_ANGLE,LV_STYLE_COLOR_FILTER_OPA,LV_STYLE_COLOR_FILTER_DSC,static_cast<lv_style_prop_t>(0)};
        static lv_style_transition_dsc_t instant;
        static bool initialized=false;
        if(!initialized){lv_style_transition_dsc_init(&instant,props,lv_anim_path_linear,0,0,nullptr);initialized=true;}
        lv_obj_set_style_transition(o,&instant,LV_STATE_DEFAULT);
        lv_obj_set_style_transition(o,&instant,LV_STATE_USER_1);
        lv_obj_set_style_outline_color(o,color(selectionEdge()),LV_STATE_USER_1);
        lv_obj_set_style_outline_width(o,2,LV_STATE_USER_1);
        lv_obj_set_style_outline_pad(o,0,LV_STATE_USER_1);
        lv_obj_set_style_border_color(o,color(selectionEdge()),LV_STATE_USER_1);
        lv_obj_set_style_bg_color(o,color(theme_==0?0xcbeed7:(type==0?selectionColor():0x123b28)),LV_STATE_USER_1);
        lv_obj_set_style_bg_grad_dir(o,LV_GRAD_DIR_NONE,LV_STATE_USER_1);
    }
    lv_obj_t* panel(lv_obj_t* parent,int width=LV_PCT(100),int height=LV_SIZE_CONTENT){
        auto* o=lv_obj_create(parent);lv_obj_set_size(o,width,height);lv_obj_set_style_bg_color(o,color(surface()),0);lv_obj_set_style_bg_opa(o,LV_OPA_COVER,0);glass(o);
        lv_obj_set_style_border_color(o,color(line()),0);lv_obj_set_style_border_width(o,1,0);
        lv_obj_set_style_radius(o,7,0);lv_obj_set_style_pad_all(o,3,0);lv_obj_set_style_pad_row(o,2,0);
        lv_obj_set_flex_flow(o,LV_FLEX_FLOW_COLUMN);lv_obj_clear_flag(o,LV_OBJ_FLAG_SCROLLABLE);return o;
    }
    lv_obj_t* row(lv_obj_t* parent,int height=LV_SIZE_CONTENT){
        auto* o=plain(parent,LV_PCT(100),height);
        lv_obj_set_flex_flow(o,LV_FLEX_FLOW_ROW);lv_obj_set_flex_align(o,LV_FLEX_ALIGN_SPACE_BETWEEN,LV_FLEX_ALIGN_CENTER,LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_column(o,3,0);return o;
    }
    lv_obj_t* field(lv_obj_t* parent,const char* title,const String& value,bool numeric,bool secret=false,int width=LV_PCT(100)){
        auto* box=plain(parent,width,42);lv_obj_set_flex_flow(box,LV_FLEX_FLOW_COLUMN);lv_obj_set_style_pad_row(box,1,0);
        auto* caption=smallLabel(box,title);lv_obj_set_style_text_color(caption,color(muted()),0);
        lv_obj_set_size(caption,LV_PCT(100),17);lv_label_set_long_mode(caption,LV_LABEL_LONG_CLIP);
        auto* ta=lv_textarea_create(box);lv_obj_set_width(ta,LV_PCT(100));
        lv_obj_set_style_text_font(ta,&busa_font,0);lv_obj_set_style_text_color(ta,color(ink()),0);lv_obj_set_style_bg_color(ta,color(paper()),0);lv_obj_set_style_bg_opa(ta,LV_OPA_COVER,0);
        lv_obj_set_style_border_color(ta,color(line()),0);lv_obj_set_style_border_width(ta,1,0);lv_obj_set_style_radius(ta,5,0);lv_obj_set_style_pad_all(ta,1,0);lv_textarea_set_one_line(ta,true);lv_obj_set_height(ta,24);lv_obj_set_scrollbar_mode(ta,LV_SCROLLBAR_MODE_OFF);
        lv_textarea_set_max_length(ta,numeric?16:220);
        if(numeric)lv_textarea_set_accepted_chars(ta,"0123456789.-,");
        lv_textarea_set_password_mode(ta,secret);lv_textarea_set_text(ta,value.c_str());
        lv_obj_add_event_cb(ta,textFocus,LV_EVENT_CLICKED,this);registerKey(ta,1,0);return ta;
    }
    void navIcon(lv_obj_t* parent,int i){
        auto& art=navArt_[i];art.header.always_zero=0;art.header.cf=LV_IMG_CF_TRUE_COLOR_ALPHA;
        art.header.w=BUSA_NAV_W;art.header.h=BUSA_NAV_H;art.data_size=BUSA_NAV_W*BUSA_NAV_H*3;art.data=BUSA_NAV_ICONS[i];
        auto* icon=lv_img_create(parent);lv_img_set_src(icon,&art);lv_img_set_antialias(icon,true);
        static_assert(BUSA_NAV_W==BUSA_NAV_H,"Navigation art must be square");
        lv_obj_set_size(icon,BUSA_NAV_W,BUSA_NAV_H);
        lv_obj_set_style_img_recolor(icon,color(theme_==0?0x007bb3:theme_==1?0xdddddd:0x91ecf4),0);
        lv_obj_set_style_img_recolor_opa(icon,LV_OPA_COVER,0);lv_obj_align(icon,LV_ALIGN_TOP_MID,0,0);
        lv_obj_clear_flag(icon,LV_OBJ_FLAG_CLICKABLE);
    }
    static String text(lv_obj_t* ta){String s=lv_textarea_get_text(ta);s.replace(',','.');return s;}
    static String value(JsonVariantConst v,int digits=1){
        if(v.isNull()||!v.is<double>())return "";
        String s(v.as<double>(),digits);s.replace('.',',');return s;
    }
    String measured(JsonVariantConst v,const char* unit,int digits=1)const{
        String s=session_.connected()?value(v,digits):String("");
        if(s.isEmpty())return String("—");s.replace('.',',');return s+unit;
    }
    static String durationText(JsonVariantConst v){
        if(!v.is<uint32_t>())return String("—");
        char out[32];busa_presentation::duration(out,sizeof(out),v.as<uint32_t>());return String(out);
    }
    void set(lv_obj_t* o,const String& s){if(o&&strcmp(lv_label_get_text(o),s.c_str()))lv_label_set_text(o,s.c_str());}
    void metric(lv_obj_t* o,const String& s){
        const auto* font=lv_txt_get_width(s.c_str(),s.length(),&busa_font,0,LV_TEXT_FLAG_NONE)>112?&busa_font_small:&busa_font;
        if(lv_obj_get_style_text_font(o,0)!=font)lv_obj_set_style_text_font(o,font,0);set(o,s);
    }
    void buildTouchModal(lv_obj_t* root){
        touchModal_=plain(root,WIDTH,HEIGHT-TOP);lv_obj_set_pos(touchModal_,0,TOP);
        lv_obj_set_style_bg_color(touchModal_,color(paper()),0);lv_obj_set_style_bg_opa(touchModal_,LV_OPA_COVER,0);
        lv_obj_add_flag(touchModal_,LV_OBJ_FLAG_CLICKABLE);
        touchTitle_=at(touchModal_,"Ввод значения",8,1);lv_obj_set_width(touchTitle_,WIDTH-16);
        lv_label_set_long_mode(touchTitle_,LV_LABEL_LONG_DOT);
        touchEditor_=lv_textarea_create(touchModal_);lv_obj_set_width(touchEditor_,WIDTH-12);lv_obj_set_pos(touchEditor_,6,22);
        lv_textarea_set_one_line(touchEditor_,true);lv_obj_set_height(touchEditor_,36);lv_obj_set_style_text_font(touchEditor_,&busa_font_value,0);
        lv_obj_set_style_bg_color(touchEditor_,color(surface()),0);lv_obj_set_style_bg_opa(touchEditor_,LV_OPA_COVER,0);
        lv_obj_set_style_text_color(touchEditor_,color(ink()),0);lv_obj_set_style_border_color(touchEditor_,color(line()),0);
        lv_obj_set_style_border_width(touchEditor_,1,0);lv_obj_set_style_pad_all(touchEditor_,2,0);lv_obj_set_scrollbar_mode(touchEditor_,LV_SCROLLBAR_MODE_OFF);
        keyboard_=lv_keyboard_create(touchModal_);lv_obj_set_size(keyboard_,WIDTH-8,140);lv_obj_align(keyboard_,LV_ALIGN_TOP_LEFT,4,62);
        busa_touch_keys::configure(keyboard_);
        lv_obj_set_style_bg_color(keyboard_,color(paper()),LV_PART_MAIN);lv_obj_set_style_bg_opa(keyboard_,LV_OPA_COVER,LV_PART_MAIN);
        lv_obj_set_style_border_width(keyboard_,0,LV_PART_MAIN);lv_obj_set_style_pad_all(keyboard_,2,LV_PART_MAIN);
        lv_obj_set_style_pad_row(keyboard_,3,LV_PART_MAIN);lv_obj_set_style_pad_column(keyboard_,3,LV_PART_MAIN);
        lv_obj_set_style_radius(keyboard_,5,LV_PART_ITEMS);
        lv_obj_set_style_bg_color(keyboard_,color(surface()),LV_PART_ITEMS);
        lv_obj_set_style_bg_color(keyboard_,color(theme_==0?0xd9eaf2:theme_==1?0x424242:0x17445a),LV_PART_ITEMS|LV_STATE_PRESSED);
        lv_obj_set_style_bg_color(keyboard_,color(surface()),LV_PART_ITEMS|LV_STATE_CHECKED);
        lv_obj_set_style_bg_opa(keyboard_,LV_OPA_COVER,LV_PART_ITEMS);
        lv_obj_set_style_text_color(keyboard_,color(ink()),LV_PART_ITEMS);
        lv_obj_set_style_text_color(keyboard_,color(ink()),LV_PART_ITEMS|LV_STATE_PRESSED);
        lv_obj_set_style_text_color(keyboard_,color(ink()),LV_PART_ITEMS|LV_STATE_CHECKED);
        lv_obj_set_style_border_width(keyboard_,1,LV_PART_ITEMS);lv_obj_set_style_border_color(keyboard_,color(line()),LV_PART_ITEMS);
        lv_obj_add_event_cb(keyboard_,keyboardEvent,LV_EVENT_VALUE_CHANGED,this);
        auto* cancel=button(touchModal_,"Отмена",340,231,false);lv_obj_set_pos(cancel,6,205);lv_obj_set_height(cancel,32);
        auto* ready=button(touchModal_,"Готово",341,231,false);lv_obj_set_pos(ready,243,205);lv_obj_set_height(ready,32);
        lv_obj_add_flag(touchModal_,LV_OBJ_FLAG_HIDDEN);
    }
    void buildNavigation(lv_obj_t* root){
        nav_=plain(root,WIDTH-6,NAV-2);lv_obj_set_pos(nav_,3,HEIGHT-NAV);
        lv_obj_set_style_radius(nav_,9,0);lv_obj_set_style_border_width(nav_,1,0);lv_obj_set_style_border_color(nav_,color(line()),0);
        lv_obj_set_style_bg_color(nav_,color(surface()),0);lv_obj_set_style_bg_opa(nav_,LV_OPA_COVER,0);glass(nav_);
        lv_obj_set_style_pad_all(nav_,1,0);lv_obj_set_style_pad_column(nav_,4,0);lv_obj_set_flex_flow(nav_,LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(nav_,LV_FLEX_ALIGN_SPACE_BETWEEN,LV_FLEX_ALIGN_CENTER,LV_FLEX_ALIGN_CENTER);
        static const char* titles[]={"Главная","Температуры","Вода и отбор","Графики","Калькулятор","Настройки"};
        for(int i=0;i<6;++i){auto* b=button(nav_,titles[i],100+i,74);lv_obj_set_height(b,38);
            lv_obj_set_style_pad_top(b,0,0);lv_obj_set_style_pad_bottom(b,0,0);
            auto* l=lv_obj_get_child(b,0);lv_obj_set_style_text_font(l,lv_txt_get_width(titles[i],strlen(titles[i]),&busa_font_nav,0,LV_TEXT_FLAG_NONE)>70?&busa_font_nav_fit:&busa_font_nav,0);lv_obj_set_style_text_letter_space(l,0,0);lv_obj_set_width(l,70);lv_label_set_long_mode(l,LV_LABEL_LONG_CLIP);lv_obj_align(l,LV_ALIGN_BOTTOM_MID,0,0);
            navIcon(b,i);navButtons_[i]=b;}
    }
    void buildHeader(lv_obj_t* root){
        auto* top=plain(root,WIDTH,TOP);lv_obj_set_pos(top,0,0);
        auto* frame=plain(top,WIDTH-4,TOP-2);lv_obj_set_pos(frame,2,1);
        lv_obj_clear_flag(frame,LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_radius(frame,6,0);
        lv_obj_set_style_bg_opa(frame,LV_OPA_COVER,0);
        lv_obj_set_style_bg_color(frame,color(theme_==2?0x09243c:surface()),0);
        lv_obj_set_style_border_width(frame,1,0);
        lv_obj_set_style_border_color(frame,color(theme_==2?0x267d9e:line()),0);
        for(int x:{122,270}){
            auto* separator=plain(top,1,16);lv_obj_set_pos(separator,x,7);
            lv_obj_set_style_bg_color(separator,color(line()),0);
            lv_obj_set_style_bg_opa(separator,LV_OPA_COVER,0);
            lv_obj_clear_flag(separator,LV_OBJ_FLAG_CLICKABLE);
        }
        auto* title=at(top,"BUSA MONITOR",6,5,&busa_font);lv_obj_set_width(title,116);
        clock_=at(top,"—",124,5,&busa_font);lv_obj_set_width(clock_,146);
        lv_label_set_long_mode(clock_,LV_LABEL_LONG_DOT);
        lv_obj_set_style_text_color(clock_,color(muted()),0);
        for(int i=0;i<3;++i){static const char* names[]={"Wi-Fi","Google","ESP32"};auto* p=plain(top,65,22);lv_obj_set_pos(p,273+i*68,5);
            lv_obj_set_style_radius(p,9,0);lv_obj_set_style_border_width(p,1,0);lv_obj_set_style_border_color(p,color(line()),0);
            statusDots_[i]=plain(p,5,5);lv_obj_set_style_radius(statusDots_[i],LV_RADIUS_CIRCLE,0);lv_obj_set_style_bg_opa(statusDots_[i],LV_OPA_COVER,0);lv_obj_set_pos(statusDots_[i],6,7);
            auto* pillLabel=at(p,names[i],15,2,&busa_font_small);
            lv_obj_set_width(pillLabel,46);lv_obj_set_style_text_align(pillLabel,LV_TEXT_ALIGN_CENTER,0);}
    }
    void build(){
        cancelKeyEdit(false);keyCount_=0;keyFocus_=-1;
        auto* root=lv_scr_act();homeArt_=nullptr;calcNotes_=nullptr;touchModal_=nullptr;touchTitle_=nullptr;keyboard_=nullptr;touchEditor_=nullptr;touchTarget_=nullptr;lv_obj_clean(root);rootStyle(root);lv_obj_clear_flag(root,LV_OBJ_FLAG_SCROLLABLE);
        buildHeader(root);
        body_=lv_obj_create(root);lv_obj_set_pos(body_,0,TOP);lv_obj_set_size(body_,WIDTH,HEIGHT-TOP-NAV);
        lv_obj_set_style_bg_color(body_,color(paper()),0);lv_obj_set_style_border_width(body_,0,0);lv_obj_set_style_radius(body_,0,0);
        lv_obj_set_style_pad_all(body_,PAD,0);lv_obj_set_style_pad_row(body_,GAP,0);lv_obj_set_flex_flow(body_,LV_FLEX_FLOW_COLUMN);
        lv_obj_clear_flag(body_,LV_OBJ_FLAG_SCROLLABLE);lv_obj_set_scrollbar_mode(body_,LV_SCROLLBAR_MODE_OFF);
        buildNavigation(root);
        buildTouchModal(root);
        render();
    }
    void render(){
        cancelKeyEdit(false);keyCount_=0;keyFocus_=-1;volumeResetPending_=0;diagQueuedAction_=0;
        if(calcNotes_){lv_obj_del(calcNotes_);calcNotes_=nullptr;}
        hideKeyboard();if(homeArt_){lv_obj_del(homeArt_);homeArt_=nullptr;}lv_obj_clean(body_);++viewGeneration_;formValid_=session_.connected();for(auto& p:fields_)p=nullptr;for(auto& p:live_)p=nullptr;for(auto& p:motion_)p=nullptr;homeAlarm_=nullptr;for(auto& p:homeTempFrames_)p=nullptr;
        wifiList_=nullptr;networkCount_=0;chart_=nullptr;graphNotice_=nullptr;graphUnit_=nullptr;for(auto& p:graphPlots_)p=nullptr;for(auto& s:series_)s=nullptr;for(auto& y:graphY_)for(auto& l:y)l=nullptr;for(auto& l:graphLegend_)l=nullptr;resultLabel_=nullptr;pageStatus_=nullptr;pageCounter_=nullptr;pageContent_="";pageOffset_=0;scanPending_=false;
        syncNavFocus();
        lv_obj_clear_flag(body_,LV_OBJ_FLAG_SCROLLABLE);lv_obj_set_scrollbar_mode(body_,LV_SCROLLBAR_MODE_OFF);
        lv_obj_set_style_pad_row(body_,page_==0?GAP:2,0);
        switch(page_){case 0:home();break;case 1:temperatures();break;case 2:water();break;case 3:graphs();break;case 4:calculator();break;case 5:settings();break;}
        lv_obj_update_layout(body_);
        for(auto* fieldObj:fields_)if(fieldObj){lv_area_t a,b;lv_obj_get_coords(fieldObj,&a);lv_obj_get_coords(lv_obj_get_parent(fieldObj),&b);
            if(a.x1<b.x1||a.x2>b.x2||a.y1<b.y1||a.y2>b.y2)Serial.printf("[UI] field bounds page=%d sub=%d\n",page_,sub_);}
        orderKeys();
        if(!keyCount_){sectionEntered_=false;syncNavFocus();}
        refresh();
        if(page_==4&&calcMode_==3&&!geometryReadAttempted_&&!waiting_&&session_.connected()){
            geometryReadAttempted_=send(Route::geometryRead,{});
        }
    }
    // Approved DESIGN-003: no separate bottom relay bar; statuses are visual only.
    void homeTemperatures(lv_obj_t* scene){
        static const int xs[]={4,4,352,352},ys[]={48,2,48,2};
        for(int i=0;i<4;++i){
            auto* frame=homeTempFrames_[i]=plain(scene,118,46);
            lv_obj_set_pos(frame,xs[i],ys[i]);
            lv_obj_set_style_radius(frame,5,0);
            lv_obj_set_style_bg_opa(frame,LV_OPA_TRANSP,0);
            lv_obj_set_style_border_width(frame,1,0);
            lv_obj_set_style_border_color(frame,color(paper()),0);
            auto* name=at(frame,i==3?"Авария":sensor(i),3,0,&busa_font_small);
            lv_obj_update_layout(name);
            auto* reading=live_[4+i]=at(frame,"—",3,lv_obj_get_height(name)+1,&busa_font_value);
            lv_obj_set_style_text_color(reading,color(colors_[i]),0);
            lv_label_set_long_mode(reading,LV_LABEL_LONG_DOT);
            for(auto* item:{name,reading}){
                lv_obj_set_width(item,110);
                lv_obj_set_style_text_align(item,i<2?LV_TEXT_ALIGN_LEFT:LV_TEXT_ALIGN_RIGHT,0);
            }
        }
    }
    void home(){
        auto* scene=plain(body_,LV_PCT(100),SCENE);
        homeArt_=plain(lv_scr_act(),BUSA_ASSET_W,BUSA_ASSET_H);
        lv_obj_set_pos(homeArt_,(WIDTH-BUSA_ASSET_W)/2,HEIGHT-NAV-BUSA_ASSET_H);
        lv_obj_clear_flag(homeArt_,LV_OBJ_FLAG_CLICKABLE);
        lv_obj_move_foreground(touchModal_);
        auto* center=homeArt_;
        auto* im=lv_img_create(center);
        lv_img_set_src(im,&art_);lv_img_set_antialias(im,true);lv_obj_center(im);
        for(unsigned i=0;i<7;++i){auto* dot=plain(center,3,3);
            lv_obj_set_style_bg_color(dot,color(i<4?0x38bdf8:0xc5fffa),0);
            lv_obj_set_style_bg_opa(dot,LV_OPA_COVER,0);
            lv_obj_set_style_radius(dot,LV_RADIUS_CIRCLE,0);motion_[i]=dot;}
        homeTemperatures(scene);
        live_[0]=at(scene,"—",7,172,&busa_font);
        lv_obj_set_width(live_[0],118);
        homeAlarm_=plain(scene,106,19);
        lv_obj_set_pos(homeAlarm_,184,0);
        lv_obj_set_style_radius(homeAlarm_,4,0);
        lv_obj_set_style_bg_opa(homeAlarm_,LV_OPA_TRANSP,0);
        lv_obj_set_style_border_width(homeAlarm_,1,0);
        lv_obj_set_style_border_color(homeAlarm_,color(0xff6473),0);
        auto* alert=at(homeAlarm_,"АВАРИЯ",2,0,&busa_font_small);
        lv_obj_set_width(alert,102);
        lv_obj_set_style_text_color(alert,color(0xff6473),0);
        lv_obj_set_style_text_align(alert,LV_TEXT_ALIGN_CENTER,0);
        lv_obj_add_flag(homeAlarm_,LV_OBJ_FLAG_HIDDEN);
        live_[1]=at(scene,"—",347,172,&busa_font);
        lv_obj_set_width(live_[1],121);
        lv_obj_set_style_text_align(live_[1],LV_TEXT_ALIGN_RIGHT,0);
        static const char* names[]={"Расход","Объём","Отбор","Собрано"};
        for(int i=0;i<4;++i){
            const int x=i<2?7:352,y=95+(i%2)*37;
            auto* caption=at(scene,names[i],x,y,&busa_font_small);
            live_[8+i]=at(scene,"—",x,y+18,&busa_font);
            for(auto* item:{caption,live_[8+i]}){
                lv_obj_set_width(item,115);
                lv_obj_set_style_text_align(item,i<2?LV_TEXT_ALIGN_LEFT:LV_TEXT_ALIGN_RIGHT,0);
            }
            lv_label_set_long_mode(live_[8+i],LV_LABEL_LONG_DOT);
        }
    }
    lv_obj_t* statusLabel(lv_obj_t* parent,int width=LV_PCT(100),int height=26){
        auto* l=smallLabel(parent,"");lv_obj_set_size(l,width,height);lv_label_set_long_mode(l,LV_LABEL_LONG_DOT);return l;
    }
    void heading(const char* text){auto* r=row(body_,18);label(r,text);pageStatus_=statusLabel(r,285,16);}
    void temperatures(){
        const auto& doc=session_.snapshot();heading("ТЕМПЕРАТУРЫ");
        static const int order[]={0,2,1,3};
        for(int lineNo=0;lineNo<2;++lineNo){auto* r=row(body_,70);
            for(int col=0;col<2;++col){int i=order[lineNo*2+col];auto* p=panel(r,235,70);lv_obj_set_style_pad_all(p,2,0);auto* head=row(p,20);
                label(head,i==3?"Авария":sensor(i));live_[i]=label(head,"—");lv_obj_set_style_text_font(live_[i],&busa_font,0);lv_obj_set_style_text_color(live_[i],color(colors_[i]),0);
                auto* fields=row(p,42);fields_[2*i]=field(fields,"ВКЛ, °C",value(doc["display_references"][i]["target"]),true,false,110);
                fields_[2*i+1]=field(fields,"ВЫКЛ, °C",value(doc["display_references"][i]["notice"]),true,false,110);}}
        button(body_,"Сохранить пороги",200);
    }
    void water(){
        heading("ВОДА И ОТБОР");auto* r=row(body_,172);
        auto* q=panel(r,235,172);label(q,"Отбор жидкости");
        live_[3]=label(q,"—");live_[4]=label(q,"—");live_[6]=label(q,"—");live_[7]=label(q,"—");
        auto* p=panel(r,235,172);label(p,"Охлаждение");live_[0]=label(p,"—");label(p,"Израсходовано");live_[1]=label(p,"—");
        for(auto* card:{q,p}){lv_obj_set_flex_align(card,LV_FLEX_ALIGN_SPACE_EVENLY,LV_FLEX_ALIGN_CENTER,LV_FLEX_ALIGN_CENTER);
            for(unsigned i=0;i<lv_obj_get_child_cnt(card);++i){auto* l=lv_obj_get_child(card,i);lv_obj_set_width(l,LV_PCT(100));lv_obj_set_style_text_align(l,LV_TEXT_ALIGN_CENTER,0);lv_label_set_long_mode(l,LV_LABEL_LONG_WRAP);}}
        for(int i:{0,1,3}){lv_obj_set_style_text_font(live_[i],&busa_font_value,0);lv_obj_set_style_text_color(live_[i],color(colors_[0]),0);}
        button(q,"Сбросить собрано",224);button(p,"Сбросить израсходовано",223);
    }
    void graphAxes(unsigned k,double low,double high){
        const int ticks=graphKind_==0?2:4;
        for(int i=0;i<ticks;++i){
            char b[32];snprintf(b,sizeof(b),graphKind_==0?"%.0f":"%.1f",high-(high-low)*i/(ticks-1));
            for(char* p=b;*p;++p)if(*p=='.')*p=',';
            lv_label_set_text(graphY_[k][i],b);
        }
    }
    void graphNotice(const char* message){
        if(!graphNotice_)return;
        set(graphNotice_,message);
        if(*message)lv_obj_clear_flag(graphNotice_,LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(graphNotice_,LV_OBJ_FLAG_HIDDEN);
    }
    void makeGraph(lv_obj_t* parent,unsigned k,int width,int height,uint32_t rgb){
        auto* plot=row(parent,height);
        const int axisWidth=graphKind_==0?34:48;
        auto* y=plain(plot,axisWidth,height);lv_obj_set_flex_flow(y,LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(y,LV_FLEX_ALIGN_SPACE_BETWEEN,LV_FLEX_ALIGN_END,LV_FLEX_ALIGN_CENTER);
        for(int i=0;i<(graphKind_==0?2:4);++i){graphY_[k][i]=smallLabel(y,"0");lv_obj_set_style_text_font(graphY_[k][i],&busa_font_nav,0);}
        auto* c=lv_chart_create(plot);graphPlots_[k]=c;lv_obj_set_size(c,width-axisWidth-3,height);
        lv_chart_set_type(c,LV_CHART_TYPE_LINE);lv_obj_set_style_pad_all(c,0,0);
        lv_chart_set_point_count(c,160);
        lv_obj_set_style_bg_color(c,color(0x000000),0);
        lv_obj_set_style_border_color(c,color(line()),0);lv_obj_set_style_bg_opa(c,LV_OPA_COVER,0);
        lv_obj_set_style_line_color(c,color(0x333333),LV_PART_MAIN);
        lv_obj_set_style_line_width(c,1,LV_PART_MAIN);lv_obj_set_style_line_width(c,graphKind_==0?2:3,LV_PART_ITEMS);
        lv_obj_set_style_line_opa(c,LV_OPA_COVER,LV_PART_ITEMS);
        lv_obj_set_style_size(c,0,LV_PART_INDICATOR);
        lv_chart_set_div_line_count(c,graphKind_==0?5:9,graphKind_==0?11:23);lv_chart_set_range(c,LV_CHART_AXIS_PRIMARY_Y,0,1000);
        series_[k]=lv_chart_add_series(c,color(rgb),LV_CHART_AXIS_PRIMARY_Y);
        lv_chart_set_all_value(c,series_[k],LV_CHART_POINT_NONE);graphAxes(k,0,graphKind_==0?125:10);
    }
    void clearGraph(){
        if(!chart_)return;
        for(unsigned i=0;i<busa_graph::spec(graphKind_).series;++i){
            lv_chart_set_all_value(graphPlots_[i],series_[i],LV_CHART_POINT_NONE);
            graphAxes(i,0,graphKind_==0?125:10);lv_chart_refresh(graphPlots_[i]);
        }
    }
    void graphs(){
        auto* r=row(body_,24);
        static const char* names[]={"Температура","Отбор","Охлаждение"};
        for(int i=0;i<3;++i){auto* b=button(r,names[i],300+i,156);lv_obj_set_height(b,24);lv_obj_set_style_pad_top(b,0,0);lv_obj_set_style_pad_bottom(b,0,0);currentMode(b,graphKind_==i);}
        const auto spec=busa_graph::spec(graphKind_);
        if(graphKind_==0){
            static_assert(24+2*83+2==HEIGHT-TOP-NAV-2*PAD,"Temperature graphs must fit the screen");
            lv_obj_set_style_pad_row(body_,1,0);
            static const int order[]={0,2,1,3};
            for(int j=0;j<2;++j){
                auto* lineRow=row(body_,83);
                for(int col=0;col<2;++col){
                    const int k=order[j*2+col];
                    auto* p=plain(lineRow,235,83);lv_obj_set_flex_flow(p,LV_FLEX_FLOW_COLUMN);lv_obj_set_style_pad_row(p,1,0);
                    graphLegend_[k]=smallLabel(p,k==3?"Авария":sensor(k));lv_obj_set_style_text_color(graphLegend_[k],color(colors_[k]),0);
                    lv_obj_set_width(graphLegend_[k],LV_PCT(100));lv_obj_set_height(graphLegend_[k],17);lv_label_set_long_mode(graphLegend_[k],LV_LABEL_LONG_WRAP);
                    lv_obj_set_style_pad_left(graphLegend_[k],37,0);lv_obj_set_style_text_align(graphLegend_[k],LV_TEXT_ALIGN_CENTER,0);
                    makeGraph(p,k,235,65,colors_[k]);
                }
            }
        }else{
            static_assert(24+15+149+4==HEIGHT-TOP-NAV-2*PAD,"Flow graph must fit the screen");
            auto* units=row(body_,15);
            auto* unitBox=plain(units,48,15);
            static const char* names[]={"°C","мл/мин","л/ч"};graphUnit_=smallLabel(unitBox,names[graphKind_]);
            lv_obj_set_style_text_font(graphUnit_,&busa_font_nav,0);lv_obj_align(graphUnit_,LV_ALIGN_LEFT_MID,0,0);
            makeGraph(body_,0,474,149,spec.color);
        }
        chart_=graphPlots_[0];
        graphNotice_=smallLabel(chart_,"");lv_obj_set_style_bg_color(graphNotice_,color(paper()),0);lv_obj_set_style_bg_opa(graphNotice_,LV_OPA_COVER,0);
        lv_obj_set_style_pad_hor(graphNotice_,3,0);lv_obj_align(graphNotice_,LV_ALIGN_TOP_MID,0,4);graphNotice("Ожидание данных");
        graphDirty_=true;requestGraph();
    }
    void requestGraph(){
        if(waiting_||!session_.connected())return;
        graphDirty_=false;lastGraph_=millis();
        if(!send(Route::chartHistory,{{"minutes",String(graphMinutes_)}}))graphNotice("Нет связи");
    }
    static const char* calcTitle(int mode){static const char* names[]={"Разбавление водой","Коррекция ареометра","Вторая перегонка","Объём куба"};return names[mode];}
    void rememberCalc(){if(page_!=4)return;for(int i=0;i<5;++i)if(fields_[i])calcInput_[calcMode_][i]=text(fields_[i]);}
    bool geometryValid()const{
        const String& a=calcInput_[3][0];const String& b=calcInput_[3][1];char *ae=nullptr,*be=nullptr;
        double d=strtod(a.c_str(),&ae),h=strtod(b.c_str(),&be);
        return a.length()&&b.length()&&ae&&be&&!*ae&&!*be&&BusaCalc::cylinder(d,h).ok;
    }
    String geometrySummary()const{
        if(!geometryValid())return "Введите внутренние размеры куба";
        String d=fmt(strtod(calcInput_[3][0].c_str(),nullptr)),h=fmt(strtod(calcInput_[3][1].c_str(),nullptr));
        return "Размеры куба: "+d+" × "+h+" см · изменить";
    }
    void clearCalc(){
        for(int i=0;i<5;++i)if(fields_[i]&&(calcMode_!=3||i==2)){calcInput_[calcMode_][i]="";lv_textarea_set_text(fields_[i],"");}
        if(calcMode_==3)calculate(false);else set(resultLabel_,"—");if(pageStatus_!=resultLabel_)set(pageStatus_,"");
    }
    void calcConditions(){
        if(calcNotes_){lv_obj_del(calcNotes_);calcNotes_=nullptr;return;}
        static const char* notes[]={"Все объёмы и крепость — при 20 °C. Учтено сжатие смеси.","Для водно-спиртового раствора без сахара, 0…40 °C. Стеклянный спиртомер, калибровка 20 °C; номинальное расширение стекла. Оценка, не поверка прибора.","Доли голов и хвостов — от абсолютного спирта (АС). Литры АС не равны фактическим объёмам фракций. Выход — расчётная оценка без дополнительных потерь.","Вертикальный цилиндр с плоским дном. Все размеры внутренние; уровень измеряется от дна. Диаметр и высота сохраняются до их изменения."};
        calcNotes_=plain(lv_scr_act(),WIDTH-8,HEIGHT-TOP-NAV-8);lv_obj_set_pos(calcNotes_,4,TOP+4);
        lv_obj_set_style_bg_color(calcNotes_,color(paper()),0);lv_obj_set_style_bg_opa(calcNotes_,LV_OPA_COVER,0);
        lv_obj_set_style_border_width(calcNotes_,1,0);lv_obj_set_style_border_color(calcNotes_,color(line()),0);
        lv_obj_add_flag(calcNotes_,LV_OBJ_FLAG_CLICKABLE);
        at(calcNotes_,"Условия расчёта",8,8);
        auto* l=at(calcNotes_,notes[calcMode_],8,35);lv_obj_set_width(l,WIDTH-30);lv_label_set_long_mode(l,LV_LABEL_LONG_WRAP);
        auto* close=button(calcNotes_,"Закрыть",334,120,false);lv_obj_align(close,LV_ALIGN_BOTTOM_MID,0,-8);
    }
    void calculator(){
        static const char* labels[4][5]={{"Объём спирта, л","Начальная крепость, %","Требуемая крепость, %","",""},{"Температура спирта, °C","Показание ареометра, %","","",""},{"Объём спирта-сырца, л","Крепость спирта-сырца, %","Крепость на выходе, %","Доля голов от АС, %","Доля хвостов от АС, %"},{"Внутренний диаметр, см","Внутренняя высота, см","Уровень жидкости, см","",""}};
        static const int counts[]={3,2,5,3};
        lv_obj_set_style_pad_row(body_,calcMode_<2?6:2,0);
        auto* tabs=plain(body_,LV_PCT(100),42);lv_obj_set_flex_flow(tabs,LV_FLEX_FLOW_COLUMN);lv_obj_set_style_pad_row(tabs,2,0);
        for(int n=0;n<2;++n){auto* r=row(tabs,20);for(int col=0;col<2;++col){int i=n*2+col;
            auto* b=button(r,calcTitle(i),320+i,234);lv_obj_set_height(b,20);
            lv_obj_set_style_pad_top(b,0,0);lv_obj_set_style_pad_bottom(b,0,0);
            auto* l=lv_obj_get_child(b,0);lv_obj_set_style_text_font(l,&busa_font_small,0);lv_label_set_long_mode(l,LV_LABEL_LONG_WRAP);currentMode(b,i==calcMode_);}}
        if(calcMode_==3){
            if(geometryExpanded_){
                auto* controls=row(body_,26);button(controls,"Сохранить и свернуть",332,235);button(controls,"Загрузить размеры",331,235);
                auto* inputs=row(body_,42);for(int i=0;i<3;++i){fields_[i]=field(inputs,labels[3][i],calcInput_[3][i],true,false,153);lv_textarea_set_placeholder_text(fields_[i],"0,00");}
            }else{
                button(body_,geometrySummary().c_str(),335);
                fields_[2]=field(body_,labels[3][2],calcInput_[3][2],true);lv_textarea_set_placeholder_text(fields_[2],"0,00");
            }
        }else{
            for(int i=0;i<counts[calcMode_];){auto* inputs=row(body_,42);const int n=calcMode_==2&&i==0?2:counts[calcMode_]-i;for(int col=0;col<n;++col,++i){fields_[i]=field(inputs,labels[calcMode_][i],calcInput_[calcMode_][i],true,false,n==2?235:153);lv_textarea_set_placeholder_text(fields_[i],"0,00");}}
        }
        auto* buttons=row(body_,22);
        button(buttons,"Рассчитать",330,153);button(buttons,calcMode_==3?"Очистить уровень":"Очистить",333,153);button(buttons,"Условия расчёта",334,153);
        for(int i=0;i<3;++i){auto* b=lv_obj_get_child(buttons,i);lv_obj_set_height(b,22);
            lv_obj_set_style_pad_top(b,0,0);lv_obj_set_style_pad_bottom(b,0,0);lv_obj_set_style_text_font(lv_obj_get_child(b,0),&busa_font_small,0);}
        auto* p=panel(body_,LV_PCT(100),calcMode_==2?36:50);lv_obj_set_style_pad_all(p,calcMode_==2?0:2,0);resultLabel_=smallLabel(p,"—");lv_obj_set_width(resultLabel_,LV_PCT(100));lv_label_set_long_mode(resultLabel_,LV_LABEL_LONG_WRAP);
        pageStatus_=resultLabel_;
        calculate(false);
    }
    void pageText(){
        if(!resultLabel_)return;
        if(!pageCounter_){
            if(diagnosticTab_==1||diagnosticTab_==8)set(resultLabel_,learningSummary(pageContent_,diagnosticTab_==8));
            return;
        }
        const char* data=pageContent_.c_str();const uint32_t size=pageContent_.length();
        // Use LVGL's own line breaking so the fixed-height page fits its actual font.
        uint32_t starts[256]={0};unsigned pages=1;uint32_t pos=0;unsigned line=0;
        while(pos<size&&pages<256){const uint32_t bytes=_lv_txt_get_next_line(data+pos,&busa_font_small,0,474,nullptr,LV_TEXT_FLAG_NONE);
            if(!bytes)break;pos+=bytes;
            if(++line==pageLines_&&pos<size){starts[pages++]=pos;line=0;}
        }
        if(pageOffset_>=pages)pageOffset_=pages-1;
        const uint32_t end=pageOffset_+1<pages?starts[pageOffset_+1]:size;
        String shown=pageContent_.substring(starts[pageOffset_],end);
        while(shown.endsWith("\n")||shown.endsWith("\r"))shown.remove(shown.length()-1);
        set(resultLabel_,shown);
        set(pageCounter_,String(pageOffset_+1)+" / "+String(pages));
    }
    void pagedResult(int height=80,unsigned lines=5){
        pageLines_=lines;resultLabel_=smallLabel(body_,"—");lv_obj_set_size(resultLabel_,LV_PCT(100),height);
        lv_label_set_long_mode(resultLabel_,LV_LABEL_LONG_WRAP);lv_obj_set_style_text_letter_space(resultLabel_,0,0);lv_obj_set_style_text_line_space(resultLabel_,0,0);
        auto* r=row(body_,26);button(r,"Предыдущая",410,152);pageCounter_=smallLabel(r,"1 / 1");button(r,"Следующая",411,152);
    }
    // The existing UART diagnostics response contains both learning groups.
    // Split it locally; the main-board API and learning commands are unchanged.
    static String learningSummary(const String& body,bool remote){
        const std::string source(body.c_str()),marker="\nИК-пульт\n";
        const auto split=source.find(marker);
        if(split==std::string::npos)return body;
        if(remote)return String(source.substr(split+marker.size()).c_str());
        const std::string keys=source.substr(0,split);
        auto line=[&](const char* prefix){
            const std::string start(prefix);
            auto pos=keys.compare(0,start.size(),start)==0?size_t(0):keys.find("\n"+start);
            if(pos==std::string::npos)return start+" —";
            if(pos!=0)++pos;
            return keys.substr(pos,keys.find('\n',pos)-pos);
        };
        const std::string result=line("Состояние:")+"\n"+line("Следующая клавиша:")+"\n"+
            line("PCF8575:")+" · "+line("Контакты:")+"\n"+line("Клавиатура:");
        return String(result.c_str());
    }
    static constexpr int settingsRightWidth=180;
    void settingsHeader(const char* title){
        auto* top=row(body_,26);label(top,title);button(top,"Все настройки",409,settingsRightWidth);
    }
    void wifiNetworkRow(){
        auto* r=row(body_,26);live_[0]=smallLabel(r,"—");lv_obj_set_width(live_[0],280);lv_label_set_long_mode(live_[0],LV_LABEL_LONG_DOT);
        button(r,"Обновить список",203,settingsRightWidth);
    }
    void styleWifiDropdown(lv_obj_t* obj){
        lv_obj_set_style_bg_opa(obj,LV_OPA_COVER,LV_PART_MAIN);
        lv_obj_set_style_radius(obj,6,LV_PART_MAIN);lv_obj_set_style_border_width(obj,1,LV_PART_MAIN);
        lv_obj_set_style_bg_color(obj,color(surface()),LV_PART_MAIN);glass(obj);
        lv_obj_set_style_text_color(obj,color(ink()),LV_PART_MAIN);
        lv_obj_set_style_border_color(obj,color(line()),LV_PART_MAIN);
    }
    void styleWifiList(lv_obj_t* list){
        if(!list)return;
        lv_obj_set_style_bg_color(list,color(paper()),LV_PART_MAIN);lv_obj_set_style_bg_opa(list,LV_OPA_COVER,LV_PART_MAIN);
        lv_obj_set_style_text_color(list,color(ink()),LV_PART_MAIN);lv_obj_set_style_text_font(list,&busa_font,LV_PART_MAIN);
        lv_obj_set_style_border_color(list,color(line()),LV_PART_MAIN);lv_obj_set_style_border_width(list,1,LV_PART_MAIN);
        lv_obj_set_style_radius(list,6,LV_PART_MAIN);lv_obj_set_style_shadow_width(list,0,LV_PART_MAIN);
        lv_obj_set_style_bg_color(list,color(accent()),LV_PART_SCROLLBAR);lv_obj_set_style_bg_opa(list,LV_OPA_COVER,LV_PART_SCROLLBAR);
        for(lv_style_selector_t state:{lv_style_selector_t(LV_STATE_DEFAULT),lv_style_selector_t(LV_STATE_CHECKED),lv_style_selector_t(LV_STATE_PRESSED),lv_style_selector_t(LV_STATE_CHECKED|LV_STATE_PRESSED)}){
            auto part=LV_PART_SELECTED|state;
            lv_obj_set_style_bg_color(list,color(theme_==0?0xcbeed7:selectionColor()),part);
            lv_obj_set_style_bg_opa(list,LV_OPA_COVER,part);
            lv_obj_set_style_text_color(list,color(theme_==0?ink():0xffffff),part);
            lv_obj_set_style_text_font(list,&busa_font,part);
        }
    }
    void diagnosticView(){
        static const char* tabs[]={"Экран","Клавиатура","Реле","Датчики","Wi-Fi / Google","ESP32","Расходомер"};
        static const char* titles[]={"Экран GUITION","Клавиатура 5×4","Блок реле","Датчики T1–T4","Wi-Fi / Google","ESP32-S3","Расходомер охлаждающей воды","Диагностический отчёт","ИК-пульт"};
        if(diagnosticTab_<0){
            settingsHeader("Диагностика");
            for(int i=0;i<6;){auto* r=row(body_,26);for(int col=0;col<3;++col,++i)button(r,tabs[i],420+i,156);}
            auto* r=row(body_,26);button(r,tabs[6],426,235);button(r,"ИК-пульт",435,235);return;
        }
        auto* top=row(body_,26);auto* title=smallLabel(top,titles[diagnosticTab_]);lv_obj_set_width(title,291);lv_label_set_long_mode(title,LV_LABEL_LONG_DOT);button(top,"Диагностика",427,settingsRightWidth);
        if(diagnosticTab_==0){
            pagedResult(51,3);
            auto* r=row(body_,26);button(r,"Погасить экран",430,235);button(r,"Разбудить экран",431,235);
            button(body_,"Тест изображения",432);
        }else if(diagnosticTab_==1||diagnosticTab_==8){
            lv_obj_set_style_pad_row(body_,1,0);
            auto* selector=row(body_,26);
            currentMode(button(selector,"Клавиатура 5×4",421,235),diagnosticTab_==1);
            currentMode(button(selector,"ИК-пульт",435,235),diagnosticTab_==8);
            resultLabel_=smallLabel(body_,"—");lv_obj_set_size(resultLabel_,LV_PCT(100),68);
            lv_label_set_long_mode(resultLabel_,LV_LABEL_LONG_DOT);
            lv_obj_set_style_text_letter_space(resultLabel_,0,0);lv_obj_set_style_text_line_space(resultLabel_,0,0);
            if(diagnosticTab_==1){
                auto* r=row(body_,26);button(r,"Начать обучение 20 клавиш",217,235);button(r,"Считать и далее",218,235);
                auto* b=row(body_,26);button(b,"Назад на шаг",219,235);button(b,"Отмена",220,235);
            }else{
                auto* ir=row(body_,26);button(ir,"Обучить пульт — 17 кнопок",433,235);button(ir,"Отменить обучение пульта",434,235);
            }
        }else if(diagnosticTab_==5||diagnosticTab_==7){
            pagedResult(85,5);button(body_,diagnosticTab_==5?"Отчёт всех модулей":"Обновить отчёт",diagnosticTab_==5?428:429);
        }else pagedResult(112,6);
        pageStatus_=statusLabel(body_,LV_PCT(100),14);
        pageContent_="Загрузка диагностики…";pageText();diagDataAvailable_=false;diagReadDue_=true;
    }
    void settings(){
        if(sub_==6){diagnosticView();return;}
        if(sub_==7)sub_=-1;
        if(sub_<0){label(body_,"НАСТРОЙКИ");static const char* names[]={"Температура","Wi-Fi","Экран","Google","Обновление ПО","Журнал событий","Диагностика","О системе","Отбор и вода"};
            static const int ids[]={400,401,402,403,408,405,406,404,412};
            for(int i=0;i<9;){auto* r=row(body_,27);for(int col=0;col<2&&i<9;++col,++i)button(r,names[i],ids[i],235);}return;}
        static const char* title[]={"Температура","Wi-Fi","Экран","Google","О системе","Журнал событий","Диагностика","","Обновление ПО","Отбор и вода"};
        settingsHeader(title[sub_]);
        const auto& d=session_.snapshot();
        if(sub_==0){static const int order[]={0,2,1,3};for(int i=0;i<4;){auto* r=row(body_,42);for(int col=0;col<2;++col,++i){int k=order[i];fields_[k]=field(r,k==3?"Авария":sensor(k),value(d["calibration_offsets"][k]),true,false,235);}}button(body_,"Сохранить поправки",202);}
        else if(sub_==1){wifiNetworkRow();
            wifiList_=lv_dropdown_create(body_);lv_obj_set_size(wifiList_,LV_PCT(100),26);lv_obj_set_style_pad_ver(wifiList_,3,LV_PART_MAIN);lv_obj_set_style_text_font(wifiList_,&busa_font,LV_PART_MAIN);styleWifiDropdown(wifiList_);lv_obj_set_style_text_font(wifiList_,LV_FONT_DEFAULT,LV_PART_INDICATOR);lv_dropdown_set_options(wifiList_,"Обновите список");registerKey(wifiList_,2,0);
            lv_obj_add_event_cb(wifiList_,dropdownOpened,LV_EVENT_READY,this);lv_obj_add_event_cb(wifiList_,dropdownChanged,LV_EVENT_VALUE_CHANGED,this);fields_[0]=field(body_,"Пароль","",false,true);lv_textarea_set_max_length(fields_[0],63);
            auto* b=row(body_,26);button(b,"Подключить",204,235);button(b,"Отключить",205,235);}
        else if(sub_==2){auto* r=row(body_,26);currentMode(button(r,"Светлая",206,235),requestedTheme_==0);currentMode(button(r,"Тёмная",207,235),requestedTheme_==1);currentMode(button(body_,"Системная · утверждённые рисунки БУСА",208),requestedTheme_==2);button(body_,"Применить и сохранить тему",221);button(body_,"Калибровка сенсора",209);}
        else if(sub_==3){live_[0]=smallLabel(body_,"Google —");auto* r=row(body_,42);fields_[0]=field(r,"Адрес Apps Script (/exec)","",false,false,235);fields_[1]=field(r,"Секрет устройства","",false,true,235);
            button(body_,"Сохранить подключение Google",210);auto* b=row(body_,26);button(b,"Проверить отправку диагностики",211,235);button(b,"Отключить передачу в Google",212,235);}
        else if(sub_==4){for(int i=0;i<5;++i){live_[i]=smallLabel(body_,"—");lv_obj_set_size(live_[i],LV_PCT(100),i==0?60:16);lv_label_set_long_mode(live_[i],LV_LABEL_LONG_WRAP);}}
        else if(sub_==5){button(body_,"Обновить журнал",213);pagedResult();}
        else if(sub_==8){auto* l=label(body_,"Обновление через локальное приложение");lv_obj_set_width(l,LV_PCT(100));lv_label_set_long_mode(l,LV_LABEL_LONG_WRAP);}
        else if(sub_==9){
            auto* tabs=row(body_,28);currentMode(button(tabs,"Отбор",413,235),collectionConfig_);currentMode(button(tabs,"Вода",414,235),!collectionConfig_);
            auto* card=panel(body_,LV_PCT(100),76);auto* title=label(card,"Коэффициент калибровки");lv_obj_set_width(title,LV_PCT(100));lv_obj_set_style_text_align(title,LV_TEXT_ALIGN_CENTER,0);
            String coefficient;
            if(collectionConfig_){auto v=d["collection"]["pulses_per_ml"];if(v.is<double>()){char s[32];snprintf(s,sizeof(s),"%.9g",v.as<double>());coefficient=s;coefficient.replace('.',',');}}
            else coefficient=value(d["water"]["pulses_per_litre"]);
            fields_[0]=field(card,collectionConfig_?"Импульсов на 1 мл":"Импульсов на 1 литр",coefficient,true);
            if(collectionConfig_)lv_textarea_set_accepted_chars(fields_[0],"0123456789.,eE+-");
            button(body_,"Сохранить коэффициент",collectionConfig_?222:201);
        }
        pageStatus_=statusLabel(body_,LV_PCT(100),sub_==6?14:24);
        if(sub_==5)send(Route::events,{{"after","0"}});
    }
    static void dropdownOpened(lv_event_t* e){
        auto* self=static_cast<Interface*>(lv_event_get_user_data(e));auto* obj=lv_event_get_target(e);
        self->focusObject(obj);
        self->styleWifiList(lv_dropdown_get_list(obj));
        if(self->keyEdit_!=obj){
            self->cancelKeyEdit(false);self->keyEdit_=obj;self->keyDropdown_=true;
            self->keyOriginalChoice_=lv_dropdown_get_selected(obj);
        }
    }
    static void dropdownChanged(lv_event_t* e){
        auto* self=static_cast<Interface*>(lv_event_get_user_data(e));auto* obj=lv_event_get_target(e);
        if(self->keyEdit_==obj&&self->keyDropdown_)self->cancelKeyEdit(false);
        self->focusObject(obj);
    }
    bool send(Route route,std::initializer_list<Arg> args){
        uint8_t bytes[apiMaxRequest]={};ApiBuilder b(bytes,sizeof(bytes),route);
        for(const auto& a:args)if(!b.add(a.key.c_str(),a.value.c_str())){set(pageStatus_,"Проверьте поля");return false;}
        return submit(route,b,bytes);
    }
    bool submit(Route route,const ApiBuilder& b,const uint8_t* bytes){
        if(waiting_||!session_.submitApi(bytes,b.size())){set(pageStatus_,"Нет связи или выполняется запрос");return false;}
        waiting_=true;pendingRoute_=route;pendingPage_=page_;pendingSub_=sub_;pendingGeneration_=viewGeneration_;if(route!=Route::diagnostics){if(route!=Route::chartHistory)set(pageStatus_,"Выполняется…");}return true;
    }
    void form(Route route,const char* key,int n){
        uint8_t bytes[apiMaxRequest]={};ApiBuilder b(bytes,sizeof(bytes),route);
        if(route==Route::calibration&&!b.add("confirm","YES"))return;
        for(int i=0;i<n;++i){String k=String(key)+i;if(!b.add(k.c_str(),text(fields_[i]).c_str())){set(pageStatus_,"Проверьте поля");return;}}
        submit(route,b,bytes);
    }
    void alarms(){
        uint8_t bytes[apiMaxRequest]={};ApiBuilder b(bytes,sizeof(bytes),Route::temperatureAlarms);
        for(int i=0;i<4;++i){
            if(!b.add((String("on")+i).c_str(),text(fields_[2*i]).c_str())||!b.add((String("off")+i).c_str(),text(fields_[2*i+1]).c_str())){set(pageStatus_,"Проверьте поля");return;}
        }
        submit(Route::temperatureAlarms,b,bytes);
    }
    void action(int id){
        if(id!=223&&id!=224)volumeResetPending_=0;
        if(id==340||id==341){touchFinish(id==341);return;}
        if(touchTarget_)return;
        if(waiting_&&page_==4&&calcMode_==3)return;
        if(id>=100&&id<106){rememberCalc();sectionEntered_=false;page_=id-100;sub_=-1;render();return;}
        if(id==407)return;
        if(id>=400&&id<409){sub_=id-400;if(sub_==2)requestedTheme_=theme_;if(sub_==6)diagnosticTab_=-1;render();return;}
        if(id==409){sub_=-1;render();return;}
        if(page_==5&&id==412){sub_=9;collectionConfig_=true;render();return;}
        if(page_==5&&sub_==9&&(id==413||id==414)){collectionConfig_=id==413;render();return;}
        if(page_==5&&sub_==6){
            if((id>=420&&id<=426)||id==435){
                const int next=id==435?8:id-420;
                if(diagnosticTab_==next)return;
                const bool switching=(diagnosticTab_==1||diagnosticTab_==8)&&(next==1||next==8);
                if(switching&&diagQueuedAction_){set(pageStatus_,"Дождитесь отправки команды");return;}
                diagnosticTab_=next;render();focusAction(switching?id:427);return;
            }
            if(id==427&&diagnosticTab_>=0){const int previous=diagnosticTab_;diagnosticTab_=-1;render();focusAction(previous==8?435:420+(previous==7?5:previous));return;}
            if(id==428&&diagnosticTab_==5){diagnosticTab_=7;render();focusAction(427);return;}
        }
        if(id==410||id==411){if(id==410){if(pageOffset_)--pageOffset_;}else if(pageOffset_<255)++pageOffset_;pageText();return;}
        if(id>=300&&id<=302){graphKind_=id-300;render();return;}
        if(id>=320&&id<=323){rememberCalc();calcMode_=id-320;render();return;}
        hideKeyboard();
        if((id==200||id==201||id==202||id==222)&&(!formValid_||!session_.connected())){set(pageStatus_,"Нет актуальных настроек. Дождитесь связи.");return;}
        if(id>=217&&id<=220&&!(page_==5&&sub_==6&&diagnosticTab_==1))return;
        if(id>=433&&id<=434&&!(page_==5&&sub_==6&&diagnosticTab_==8))return;
        if(page_==5&&sub_==6&&diagnosticTab_>=0&&waiting_&&pendingRoute_==Route::diagnostics&&
            ((id>=217&&id<=220)||(id>=430&&id<=434))){
            if(!diagQueuedAction_)diagQueuedAction_=id;
            set(pageStatus_,"Дождитесь ответа…");return;
        }
        switch(id){
            case 223:case 224:{
                if(page_!=2||waiting_||!session_.connected()){volumeResetPending_=0;set(pageStatus_,"Нет связи или выполняется запрос");break;}
                if(volumeResetPending_!=id||uint32_t(millis()-volumeResetAt_)>5000){
                    volumeResetPending_=id;volumeResetAt_=millis();set(pageStatus_,"Повторите нажатие для сброса");break;
                }
                volumeResetPending_=0;send(Route::resetVolume,{{"confirm","YES"},{"target",id==223?"water":"collection"}});break;
            }
            case 200:alarms();break;
            case 201:if(page_==5&&sub_==9&&!collectionConfig_&&fields_[0])send(Route::waterCoefficient,{{"confirm","YES"},{"pulses_per_litre",text(fields_[0])}});break;
            case 222:if(page_==5&&sub_==9&&collectionConfig_&&fields_[0])send(Route::collectionCoefficient,{{"confirm","YES"},{"pulses_per_ml",text(fields_[0])}});break;
            case 202:form(Route::calibration,"offset",4);break;
            case 203:
                if(page_!=5||sub_!=1||!wifiList_)break;
                if(scanPending_||(waiting_&&pendingRoute_==Route::wifiScan&&pendingGeneration_==viewGeneration_)){set(pageStatus_,"Поиск сетей…");break;}
                if(send(Route::wifiScan,{{"start","1"},{"fresh","1"}})){
                    scanPending_=false;networkCount_=0;closeWifiList();
                    lv_dropdown_set_options(wifiList_,"Поиск сетей…");lv_dropdown_set_selected(wifiList_,0);set(pageStatus_,"Поиск сетей…");
                }
                break;
            case 204:{unsigned i=lv_dropdown_get_selected(wifiList_);if(i>0&&i<=networkCount_)send(Route::wifiConnect,{{"ssid",networks_[i-1]},{"pass",lv_textarea_get_text(fields_[0])}});else set(pageStatus_,"Выберите сеть");break;}
            case 205:send(Route::wifiDisconnect,{});break;
            case 206:case 207:case 208:requestedTheme_=id-206;render();break;
            case 221:themeSynced_=false;send(Route::theme,{{"confirm","YES"},{"mode",String(requestedTheme_)}});break;
            case 209:startCalibration();break;
            case 210:send(Route::googleConfig,{{"url",lv_textarea_get_text(fields_[0])},{"token",lv_textarea_get_text(fields_[1])}});break;
            case 211:send(Route::googleTest,{{"confirm","YES"}});break;
            case 212:send(Route::googleOff,{{"confirm","YES"}});break;
            case 213:send(Route::events,{{"after","0"}});break;
            case 429:if(page_==5&&sub_==6&&diagnosticTab_==7)diagReadDue_=true;break;
            case 430:case 431:case 432:case 433:case 434:{
                if(page_!=5||sub_!=6||diagnosticTab_!=(id<433?0:8))break;
                static const char* commands[]={"sleep","wake","test","ir_start","ir_cancel"};
                send(Route::diagnosticAction,{{"confirm","YES"},{"action",commands[id-430]}});break;
            }
            case 217:send(Route::keypadStart,{{"confirm","YES"}});break;
            case 218:send(Route::keypadNext,{{"confirm","YES"}});break;
            case 219:send(Route::keypadUndo,{{"confirm","YES"}});break;
            case 220:send(Route::keypadCancel,{{"confirm","YES"}});break;
            case 330:calculate();if(calcMode_==3&&geometryExpanded_&&geometryValid())action(332);break;
            case 333:clearCalc();break;
            case 334:calcConditions();break;
            case 331:if(calcMode_==3){rememberCalc();geometryReadAttempted_=send(Route::geometryRead,{});}break;
            case 332:if(calcMode_==3&&geometryExpanded_){rememberCalc();if(!geometryValid()){set(resultLabel_,"Проверьте размеры");break;}send(Route::geometrySave,{{"confirm","YES"},{"diameter",calcInput_[3][0]},{"height",calcInput_[3][1]}});}break;
            case 335:if(calcMode_==3){rememberCalc();geometryExpanded_=true;render();}break;
        }
    }
    static String fmt(double v){String s(v,1);s.replace('.',',');return s;}
    void calculate(bool explicitRequest=true){
        static const int counts[]={3,2,5,3};double v[5]={};
        for(int i=0;i<counts[calcMode_];++i){
            if(fields_[i])calcInput_[calcMode_][i]=text(fields_[i]);
            String s=calcInput_[calcMode_][i];char* e=nullptr;v[i]=strtod(s.c_str(),&e);
            if(calcMode_==3&&i==2&&s.isEmpty())continue;
            if(s.isEmpty()||*e||!std::isfinite(v[i])){set(resultLabel_,explicitRequest?"Проверьте значения":"—");return;}
        }
        BusaCalc::Result r;
        if(calcMode_==0)r=BusaCalc::dilute(v[0],v[1],v[2]);
        else if(calcMode_==1)r=BusaCalc::correct(v[0],v[1]);
        else if(calcMode_==2)r=BusaCalc::fraction(v[0],v[1],v[2],v[3],v[4]);
        else r=calcInput_[3][2].isEmpty()?BusaCalc::cylinder(v[0],v[1]):BusaCalc::cylinder(v[0],v[1],v[2]);
        if(!r.ok){set(resultLabel_,"Недопустимые значения");return;}
        if(calcMode_==0)set(resultLabel_,"Необходимо долить воды: "+fmt(r.water)+" л\nИтоговый объём: "+fmt(r.total)+" л");
        else if(calcMode_==1)set(resultLabel_,"Крепость при 20 °C: "+fmt(r.strength)+" % об.");
        else if(calcMode_==2)set(resultLabel_,"Абсолютный спирт: "+fmt(r.absolute)+" л АС"+"   "+"Головы: "+fmt(r.heads)+" л АС"+"\n"+"Хвосты: "+fmt(r.tails)+" л АС"+"   "+"Выход продукта: "+fmt(r.product)+" л");
        else set(resultLabel_,"Полный объём: "+fmt(r.capacity)+" л"+(r.levelKnown?String("\nОбъём жидкости: ")+fmt(r.liquid)+" л":""));
    }
    void handleResult(int code,const String& body){
        if(calibrating_||pendingPage_!=page_||pendingSub_!=sub_||pendingGeneration_!=viewGeneration_)return;
        if(pendingRoute_==Route::diagnostics){
            const bool success=session_.connected()&&code==200&&body.length()>0&&body.length()<=8192;
            pageContent_=success?body:String("Диагностика недоступна · код ")+code;
            pageText();if(!diagDataAvailable_||!success)set(pageStatus_,success?"":"Нет актуальных данных");
            diagDataAvailable_=success;
            return;
        }
        if((pendingRoute_==Route::diagnosticAction||(pendingRoute_>=Route::keypadStart&&pendingRoute_<=Route::keypadCancel))&&
            code!=200)diagReadDue_=true; // Reconcile state; never blindly repeat a mutation.
        if(code<200||code>=300){if(pendingRoute_==Route::wifiScan){scanPending_=false;networkCount_=0;lv_dropdown_set_options(wifiList_,"Обновите список");}if(pendingRoute_==Route::chartHistory){clearGraph();graphNotice(code==0?"Нет связи":"Ошибка данных графика");return;}set(pageStatus_,code==0?String("Ответ не получен; проверьте состояние"):String("Ошибка ")+code+": "+body.substring(0,100));return;}
        if(pendingRoute_!=Route::chartHistory)set(pageStatus_,"Выполнено");
        if(pendingRoute_==Route::geometryRead&&calcMode_==3){JsonDocument d;if(deserializeJson(d,body)){set(resultLabel_,"Ошибка загрузки размеров");return;}
            rememberCalc();for(int i=0;i<2;++i)calcInput_[3][i]=d[i?"height":"diameter"]|"";
            geometryExpanded_=!geometryValid();render();return;}
        if(pendingRoute_==Route::geometrySave&&calcMode_==3){geometryExpanded_=false;render();return;}
        if(pendingRoute_==Route::diagnosticAction||(pendingRoute_>=Route::keypadStart&&pendingRoute_<=Route::keypadCancel)){
            set(pageStatus_,body);diagReadDue_=true;
            if(diagnosticTab_==1||diagnosticTab_==8){pageContent_=body;pageOffset_=0;pageText();}
            return;
        }
        if(pendingRoute_==Route::referenceEdit||pendingRoute_==Route::calibrationEdit){set(pageStatus_,body);return;}
        if(pendingRoute_==Route::theme){themeSynced_=true;theme_=requestedTheme_;prefs_.putUChar("theme",theme_);build();return;}
        if(pendingRoute_==Route::wifiConnect||pendingRoute_==Route::googleConfig){if(fields_[0]&&pendingRoute_==Route::wifiConnect)lv_textarea_set_text(fields_[0],"");if(fields_[1]&&pendingRoute_==Route::googleConfig)lv_textarea_set_text(fields_[1],"");}
        if(pendingRoute_==Route::wifiScan){JsonDocument d;if(deserializeJson(d,body)){scanPending_=false;set(pageStatus_,"Ошибка списка сетей");lv_dropdown_set_options(wifiList_,"Обновите список");return;}scanPending_=d["scanning"]|false;
            if(scanPending_){set(pageStatus_,"Поиск сетей…");return;}
            networkCount_=0;String options="Выберите сеть";
            for(JsonObjectConst n:d["networks"].as<JsonArrayConst>()){if(networkCount_>=32)break;const char* ssid=n["ssid"]|"";if(!*ssid)continue;networks_[networkCount_++]=ssid;String display=ssid;display.replace('\n',' ');display.replace('\r',' ');if(options.length())options+="\n";options+=display+" ("+String(n["rssi"]|0)+")";}
            closeWifiList();lv_dropdown_set_options(wifiList_,networkCount_?options.c_str():"Нет сетей");lv_dropdown_set_selected(wifiList_,0);set(pageStatus_,d["error"]|"");if(networkCount_)offerWifiChoices();return;}
        if(pendingRoute_==Route::chartHistory&&chart_){
            JsonDocument d;busa_graph::Scale scale;
            if(deserializeJson(d,body)||!busa_graph::analyze(d.as<JsonObjectConst>(),graphKind_,graphMinutes_,scale)){
                clearGraph();graphNotice("Ошибка данных графика");return;
            }
            for(unsigned k=0;k<busa_graph::spec(graphKind_).series;++k){
                auto arr=busa_graph::samples(d.as<JsonObjectConst>(),graphKind_,k);
                const auto bounds=graphKind_==0?busa_graph::temperatureBounds(arr):busa_graph::Bounds{0,scale.high};
                auto* plot=graphPlots_[k];lv_chart_set_point_count(plot,scale.count);
                for(unsigned i=0;i<scale.count;++i){
                    JsonVariantConst v=arr[i];
                    lv_chart_set_value_by_id(plot,series_[k],i,busa_graph::valid(v)?lv_coord_t(busa_graph::coordinate(v.as<double>(),bounds)):LV_CHART_POINT_NONE);
                }
                graphAxes(k,bounds.low,bounds.high);lv_chart_refresh(plot);
            }
            const char* notice=busa_graph::state(d.as<JsonObjectConst>(),graphKind_,scale);
            graphNotice(strcmp(notice,"Данные с включения")==0?"":notice);return;}
        if(pendingRoute_==Route::events){JsonDocument d;if(deserializeJson(d,body)){set(pageStatus_,"Ошибка журнала");return;}String s;
            for(JsonObjectConst e:d["events"].as<JsonArrayConst>()){s+=durationText(e["uptime_ms"])+"  "+String(e["text"]|"")+"\n";if(s.length()>7000)break;}pageContent_=s.length()?s:"Нет событий";pageOffset_=0;pageText();}
    }
    struct KeyControl {lv_obj_t* obj;uint8_t type;int id;};
    void registerKey(lv_obj_t* obj,uint8_t type,int id){
        if(keyCount_>=int(sizeof(keyControls_)/sizeof(keyControls_[0])))return;
        keyControls_[keyCount_++]={obj,type,id};
        focusStyle(obj,type);
    }
    void orderKeys(){
        busa_focus::Rect bounds[64];unsigned order[64];KeyControl sorted[64];
        for(int i=0;i<keyCount_;++i){lv_area_t a;lv_obj_get_coords(keyControls_[i].obj,&a);bounds[i]={a.x1,a.y1,a.x2-a.x1+1,a.y2-a.y1+1};}
        busa_focus::orderControls(bounds,keyCount_,order);for(int i=0;i<keyCount_;++i)sorted[i]=keyControls_[order[i]];
        for(int i=0;i<keyCount_;++i)keyControls_[i]=sorted[i];
    }
    void focusKey(int index){
        if(!keyCount_)return;
        if(keyFocus_>=0&&keyFocus_<keyCount_)lv_obj_clear_state(keyControls_[keyFocus_].obj,LV_STATE_USER_1);
        sectionEntered_=true;keyFocus_=(index+keyCount_)%keyCount_;syncNavFocus();
        auto* obj=keyControls_[keyFocus_].obj;lv_obj_add_state(obj,LV_STATE_USER_1);
    }
    void focusAction(int id){
        for(int i=0;i<keyCount_;++i)if(keyControls_[i].type==0&&keyControls_[i].id==id){focusKey(i);return;}
    }
    void moveKeyFocus(busa_focus::Direction direction){
        if(!keyCount_)return;
        if(!sectionEntered_||keyFocus_<0){focusKey(direction==busa_focus::Direction::up?keyCount_-1:0);return;}
        busa_focus::Rect bounds[64];
        for(int i=0;i<keyCount_;++i){lv_area_t a;lv_obj_get_coords(keyControls_[i].obj,&a);bounds[i]={a.x1,a.y1,a.x2-a.x1+1,a.y2-a.y1+1};}
        const int next=busa_focus::neighbor(bounds,keyCount_,keyFocus_,direction);
        if(next>=0&&next!=keyFocus_)focusKey(next);
    }
    void focusObject(lv_obj_t* obj){for(int i=0;i<keyCount_;++i)if(keyControls_[i].obj==obj){focusKey(i);return;}}
    void activateButton(lv_obj_t* obj,int id){
        cancelKeyEdit(false);
        const uint32_t generation=viewGeneration_;
        const bool enteringLearning=page_==5&&sub_==6&&diagnosticTab_<0&&(id==421||id==435);
        if(id<100||id>=106){sectionEntered_=true;focusObject(obj);}
        action(id);
        // Keep the explicit child-entry focus even when the new view reuses the tab ID.
        if(sectionEntered_&&generation!=viewGeneration_&&!enteringLearning)focusAction(id);
    }
    int fieldIndex(lv_obj_t* obj)const{for(int i=0;i<8;++i)if(fields_[i]==obj)return i;return -1;}
    void keyHint(const String& s){set(pageStatus_?pageStatus_:resultLabel_,s);}
    void cancelKeyEdit(bool restore){
        if(keyEdit_){if(keyDropdown_){if(restore)lv_dropdown_set_selected(keyEdit_,keyOriginalChoice_);lv_dropdown_close(keyEdit_);}else if(restore)lv_textarea_set_text(keyEdit_,keyOriginal_.c_str());}
        keyEdit_=nullptr;keyDropdown_=false;keyOriginal_="";keyConfirm_=-1;lastTapKey_=-1;lastTapAt_=0;
    }
    void beginKeyEdit(const KeyControl& c){
        hideKeyboard();keyEdit_=c.obj;keyDropdown_=c.type==2;lastTapKey_=-1;tapMode_=0;
        if(keyDropdown_){keyOriginalChoice_=lv_dropdown_get_selected(keyEdit_);lv_dropdown_open(keyEdit_);return;}
        keyOriginal_=lv_textarea_get_text(keyEdit_);lv_textarea_set_cursor_pos(keyEdit_,LV_TEXTAREA_CURSOR_LAST);
    }
    void closeWifiList(){
        if(keyEdit_==wifiList_)cancelKeyEdit(false);
        else if(wifiList_)lv_dropdown_close(wifiList_);
    }
    void offerWifiChoices(){
        // Do not steal focus from password entry or another action during a scan.
        if(touchTarget_||keyEdit_||!sectionEntered_||keyFocus_<0||keyFocus_>=keyCount_)return;
        const auto& focused=keyControls_[keyFocus_];if(focused.type!=0||focused.id!=203)return;
        for(int i=0;i<keyCount_;++i)if(keyControls_[i].obj==wifiList_){focusKey(i);beginKeyEdit(keyControls_[i]);return;}
    }
    static int keyDigit(uint8_t k){static const uint8_t map[]={17,4,5,6,8,9,10,12,13,14};for(int i=0;i<10;++i)if(map[i]==k)return i;return -1;}
    static const char* tapLetters(int digit,int mode){
        static const char* lower[]={"0",".,!?1","abc2","def3","ghi4","jkl5","mno6","pqrs7","tuv8","wxyz9"};
        static const char* upper[]={"0",".,!?1","ABC2","DEF3","GHI4","JKL5","MNO6","PQRS7","TUV8","WXYZ9"};
        static const char* symbols[]={"0"," .,!?:;1","@#_$2","%&*3","()-4","+={}5","[]~6","/\\|7","<>8","^'\"9"};
        return mode==0?lower[digit]:mode==1?upper[digit]:symbols[digit];
    }
    bool keySaveReference(int index,bool clear){
        if(index<0||index>=8||!formValid_||!session_.connected())return false;
        if(page_==1)return send(Route::referenceEdit,{{"confirm","YES"},{"sensor",String(index/2)},{"field",String(index%2)},{"op",clear?"clear":"set"},{"value",clear?String(""):text(fields_[index])}});
        if(page_==5&&sub_==0&&index<4)return send(Route::calibrationEdit,{{"confirm","YES"},{"sensor",String(index)},{"op",clear?"clear":"set"},{"value",clear?String("0"):text(fields_[index])}});
        return false;
    }
    void adjustCalibrationKey(lv_obj_t* obj,uint8_t k){
        String v=text(obj);float x=constrain(roundf((v.toFloat()+(k==7?.1f:-.1f))*10)/10,-10.0f,10.0f);
        lv_textarea_set_text(obj,String(x,1).c_str());
    }
    void editTextKey(lv_obj_t* obj,uint8_t k,uint32_t at){
        const bool numeric=lv_textarea_get_accepted_chars(obj)!=nullptr;
        if(k==busa_keys::deleteChar){lv_textarea_del_char(obj);lastTapKey_=-1;return;}
        if(k==0){if(numeric)lv_textarea_set_text(obj,"");else lv_textarea_del_char(obj);lastTapKey_=-1;return;}
        if(k==16||k==18){if(k==16)lv_textarea_cursor_left(obj);else lv_textarea_cursor_right(obj);lastTapKey_=-1;return;}
        if(k==7||k==11){
            if(!numeric){tapMode_=(tapMode_+(k==7?3:1))%4;lastTapKey_=-1;static const char* modes[]={"abc","ABC","123","SYM"};keyHint(modes[tapMode_]);if(touchTarget_)lv_keyboard_set_mode(keyboard_,tapMode_==0?LV_KEYBOARD_MODE_TEXT_LOWER:tapMode_==1?LV_KEYBOARD_MODE_TEXT_UPPER:LV_KEYBOARD_MODE_SPECIAL);}
            else if(page_==5&&sub_==0)adjustCalibrationKey(obj,k);
            else lv_textarea_set_cursor_pos(obj,k==7?0:LV_TEXTAREA_CURSOR_LAST);
            return;
        }
        if(k==busa_keys::longZero){const char* v=lv_textarea_get_text(obj);if(!numeric||(!strchr(v,',')&&!strchr(v,'.')))lv_textarea_add_char(obj,',');lastTapKey_=-1;return;}
        int digit=keyDigit(k);if(digit<0)return;
        if(numeric||tapMode_==2||digit==0){lv_textarea_add_char(obj,'0'+digit);lastTapKey_=-1;return;}
        const char* letters=tapLetters(digit,tapMode_);const size_t n=strlen(letters);
        if(lastTapKey_==k&&uint32_t(at-lastTapAt_)<950&&lv_textarea_get_cursor_pos(obj)>0){tapIndex_=(tapIndex_+1)%n;lv_textarea_del_char(obj);}
        else tapIndex_=0;
        lv_textarea_add_char(obj,letters[tapIndex_]);lastTapKey_=k;lastTapAt_=at;return;
    }
    void physicalKey(uint8_t k,uint32_t at){
        if(testOverlay_||displaySleeping_||calibrating_||!session_.connected()||k==2||k==3)return;
        if(waiting_&&page_==4&&calcMode_==3)return;
        if(k!=19)volumeResetPending_=0;
        if(touchTarget_){
            if(k==15||k==19)touchFinish(k==19);
            else editTextKey(touchEditor_,k,at);
            return;
        }
        if(calcNotes_){if(k==15||k==19)calcConditions();return;}
        if(keyConfirm_>=0){
            const int i=keyConfirm_;keyConfirm_=-1;
            if(k==19){if(keySaveReference(i,true))lv_textarea_set_text(fields_[i],"");}
            else keyHint("Удаление отменено");
            return;
        }
        if(keyEdit_&&keyDropdown_&&!lv_dropdown_is_open(keyEdit_))cancelKeyEdit(false);
        if(keyEdit_){
            auto* obj=keyEdit_;const int index=fieldIndex(obj);
            if(k==15){cancelKeyEdit(true);keyHint("Изменение отменено");return;}
            if(keyDropdown_){
                if(k==19){cancelKeyEdit(false);return;}
                unsigned n=lv_dropdown_get_option_cnt(obj);if(n>1&&(k==7||k==11)){unsigned i=lv_dropdown_get_selected(obj);if(k==7&&i>0)--i;else if(k==11&&i+1<n)++i;lv_dropdown_set_selected(obj,i);lv_dropdown_close(obj);lv_dropdown_open(obj);}
                return;
            }
            if(k==19){
                if(page_==1||(page_==5&&sub_==0)){if(!keySaveReference(index,false)){keyHint("Не удалось отправить значение");return;}}
                cancelKeyEdit(false);
                if(page_==4){calculate();}
                return;
            }
            editTextKey(obj,k,at);return;
        }
        if(sectionEntered_&&keyFocus_>=0&&keyFocus_<keyCount_&&keyControls_[keyFocus_].type==1&&
           (keyDigit(k)>=0||k==busa_keys::deleteChar||k==busa_keys::longZero)){
            beginKeyEdit(keyControls_[keyFocus_]);editTextKey(keyEdit_,k,at);return;
        }
        using busa_focus::Nav;
        switch(busa_focus::route(k,sectionEntered_,page_==5&&sub_>=0)){
            case Nav::previousSection:action(100+(page_+5)%6);return;
            case Nav::nextSection:action(100+(page_+1)%6);return;
            case Nav::enter:focusKey(0);return;
            case Nav::leave:
                if(keyFocus_>=0&&keyFocus_<keyCount_)lv_obj_clear_state(keyControls_[keyFocus_].obj,LV_STATE_USER_1);
                keyFocus_=-1;sectionEntered_=false;syncNavFocus();return;
            case Nav::backChild:{if(sub_==6&&diagnosticTab_>=0){action(427);return;}
                const int id=sub_==9?412:400+sub_;action(409);sectionEntered_=true;focusAction(id);return;}
            case Nav::up:moveKeyFocus(busa_focus::Direction::up);return;
            case Nav::down:moveKeyFocus(busa_focus::Direction::down);return;
            case Nav::left:moveKeyFocus(busa_focus::Direction::left);return;
            case Nav::right:moveKeyFocus(busa_focus::Direction::right);return;
            case Nav::activate:{
                if(!keyCount_)return;
                if(keyFocus_<0){focusKey(0);return;}
                const KeyControl c=keyControls_[keyFocus_];
                if(c.type==0)activateButton(c.obj,c.id);
                else beginKeyEdit(c);
                return;}
            case Nav::none:break;
        }
        if(k==0){
            if(keyFocus_>=0&&keyControls_[keyFocus_].type==1){const int i=fieldIndex(keyControls_[keyFocus_].obj);
                if(page_==1&&i>=0&&formValid_){keyConfirm_=i;keyHint("Удалить порог? ENT — да, ESC — нет");return;}
                if(page_==5&&sub_==0&&i>=0&&keySaveReference(i,true)){lv_textarea_set_text(fields_[i],"0.0");return;}}
            if(page_==4)clearCalc();
        }
    }
    void showDisplayTest(uint32_t now){
        if(testOverlay_)lv_obj_del(testOverlay_);
        auto* layer=lv_layer_top();testOverlay_=plain(layer,WIDTH,HEIGHT);
        lv_obj_set_style_bg_color(testOverlay_,color(0),0);lv_obj_set_style_bg_opa(testOverlay_,LV_OPA_COVER,0);
        lv_obj_add_flag(testOverlay_,LV_OBJ_FLAG_CLICKABLE);auto* l=label(testOverlay_,"BUSA MONITOR");
        lv_obj_set_style_text_color(l,color(0xffffff),0);lv_obj_set_style_text_font(l,&busa_font_value,0);lv_obj_center(l);testUntil_=now+5000;
    }
    void consumeKeys(uint32_t now){
        if(!session_.connected()){keyCursor_.reset();return;}
        auto q=session_.snapshot()["keypad_input"];if(q.isNull()){keyCursor_.reset();return;}
        auto a=q["events"].as<JsonArrayConst>();if(a.isNull()||a.size()>busa_keys::capacity){keyCursor_.reset();return;}
        busa_keys::Event events[busa_keys::capacity]={};size_t n=0;
        for(JsonArrayConst e:a){if(e.size()!=3||!e[0].is<uint32_t>()||!e[1].is<uint8_t>()||!e[2].is<uint32_t>()){keyCursor_.reset();return;}events[n++]={e[0].as<uint32_t>(),e[2].as<uint32_t>(),e[1].as<uint8_t>()};}
        bool sleep=q["sleep"]|false;if(sleep!=displaySleeping_){displaySleeping_=sleep;hw_.backlight(!sleep);if(sleep)cancelKeyEdit(true);}
        const uint32_t test=q["test_seq"]|0u;
        const auto result=keyCursor_.consume(q["boot"]|0u,q["head"]|0u,events,n,[&](const busa_keys::Event& e){physicalKey(e.code,now-e.age);});
        if(result==busa_keys::Result::lost){cancelKeyEdit(true);keyHint("Пропущен ввод клавиатуры; повтори нажатие");}
        if(result!=busa_keys::Result::baseline&&test!=lastTestSeq_&&!sleep)showDisplayTest(now);
        lastTestSeq_=test;
    }
    void refresh(){
        const auto& d=session_.snapshot();const bool ok=session_.connected();
        const bool settingsForm=page_==1||(page_==5&&(sub_==0||sub_==9));
        if(settingsForm&&!ok)formValid_=false;
        if(settingsForm&&ok&&!formValid_){render();return;}
        const bool indicators[]={ok&&(d["station"]["connected"]|false),ok&&(d["network_indicators"]["internet"]|false),ok};
        for(int i=0;i<3;++i)setBg(statusDots_[i],indicators[i]?0x53d486:0x8297a1);
        String clock=ok?String(d["clock"]["datetime"]|"—"):String("—");set(clock_,clock.substring(0,busa_presentation::clockLength(clock.c_str())));
        if(page_==3&&chart_){if(!ok){clearGraph();graphNotice("Нет связи");}if(graphKind_==0)for(int i=0;i<4;++i){String s=i==3?"Авария":sensor(i);s+=" "+measured(d["temperatures"][i]["c"]," °C");set(graphLegend_[i],s);}}
        if(page_==0){
            const auto sound=d["sound_alerts"];
            const auto cube=sound["channels"][0];
            const auto top=sound["channels"][3];
            const auto channels=sound["channels"];
            // K1 is the steady normal sound. K2/K3 are timed notifications; K4 is the T4 warning.
            // These labels are monitoring indicators, never physical valve or power feedback.
            const bool known=ok&&channels[0]["sound_on"].is<bool>()&&channels[1]["sound_on"].is<bool>()&&
                channels[2]["sound_on"].is<bool>()&&channels[3]["sound_on"].is<bool>();
            const bool k2=known&&(channels[1]["sound_on"]|false);
            const bool k3=known&&(channels[2]["sound_on"]|false);
            const bool k4=known&&(channels[3]["sound_on"]|false);
            const bool topOn=ok&&(top["t4_condition"]|false);
            const bool alarmOn=topOn||k4;
            const bool triggered=k2||k3||alarmOn;
            const bool waterAlert=ok&&(sound["buzzer"]["sensors"][0]["condition_active"]|false);
            const bool columnAlert=ok&&(sound["buzzer"]["sensors"][1]["condition_active"]|false);
            const bool marked[]={waterAlert,columnAlert,k3,alarmOn};
            for(int i=0;i<4;++i){
                if(homeTempFrames_[i])lv_obj_set_style_border_color(homeTempFrames_[i],
                    color(marked[i]?(i==3?0xff6473:0xffc76d):paper()),0);
                set(live_[4+i],measured(d["temperatures"][i]["c"]," °C",1));
            }
            if(homeAlarm_){if(alarmOn)lv_obj_clear_flag(homeAlarm_,LV_OBJ_FLAG_HIDDEN);
                           else lv_obj_add_flag(homeAlarm_,LV_OBJ_FLAG_HIDDEN);}
            const bool normal=known&&!triggered;
            set(live_[0],!known?"ТЭН —":normal?"ТЭН вкл.":"ТЭН откл.");
            set(live_[1],!known?"Кран —":normal?"Кран открыт":"Кран закрыт");
            setInk(live_[0],!known?muted():normal?0x53d486:0xff6473);
            setInk(live_[1],!known?muted():normal?0x53d486:0xff6473);
            const auto rate=d["water"]["lpm"];
            metric(live_[8],ok&&!rate.isNull()?fmt(rate.as<double>()*60)+" л/ч":"—");
            metric(live_[9],measured(d["water"]["total_l_estimate"]," л",1));
            metric(live_[10],measured(d["collection"]["ml_per_min"]," мл/мин",1));
            metric(live_[11],measured(d["collection"]["total_ml"]," мл",1));
        }else if(page_==1){for(int i=0;i<4;++i)set(live_[i],measured(d["temperatures"][i]["c"]," °C",1));}
        else if(page_==2){auto rate=d["water"]["lpm"];set(live_[0],ok&&!rate.isNull()?fmt(rate.as<double>()*60)+" л/ч":"—");
            set(live_[1],measured(d["water"]["total_l_estimate"]," л",1));
            set(live_[3],measured(d["collection"]["ml_per_min"]," мл/мин",1));
            auto collectionRate=d["collection"]["ml_per_min"];set(live_[6],ok&&collectionRate.is<double>()?fmt(collectionRate.as<double>()*0.06)+" л/ч":"— л/ч");
            auto duration=d["collection"]["duration_ms"];if(duration.isNull())duration=d["collection"]["elapsed_ms"];
            set(live_[7],String("Время отбора: ")+(ok?durationText(duration):String("—")));
            set(live_[4],"Собрано: "+measured(d["collection"]["total_ml"]," мл",1));}
        else if(page_==5){
            if(sub_==1)set(live_[0],ok?String(d["station"]["ssid"]|"—"):"Нет связи");
            else if(sub_==3)set(live_[0],ok?String("Google: ")+String(d["google"]["configured"].as<bool>()?"настроен":"не настроен")+" · код "+String(d["google"]["state"]|0):"Нет связи");
            else if(sub_==4){set(live_[0],ok?String(busa_presentation::firmwareLabel(d["firmware"]|"—")):"Нет связи");set(live_[1],String("Время работы: ")+(ok?durationText(d["uptime_ms"]):String("—")));
                set(live_[2],"Сеть: "+String(ok&&(d["wifi"]["sta_connected"]|false)?(d["station"]["ssid"]|"—"):"—"));set(live_[3],"RAM: "+measured(d["esp32"]["free_heap_bytes"]," байт",0));set(live_[4],"PSRAM: "+measured(d["performance"]["psram_total_bytes"]," байт",0));}
            else if(sub_==6&&diagnosticTab_>=0&&!ok){
                pageContent_="Нет связи с основной платой";pageText();diagDataAvailable_=false;diagReadDue_=true;
            }
        }
    }
    void animate(uint32_t now){
        const auto& d=session_.snapshot();bool water=session_.connected()&&!d["water"]["lpm"].isNull()&&d["water"]["lpm"].as<float>()>0;
        bool temp=session_.connected()&&!d["temperatures"][2]["c"].isNull();
        for(int i=0;i<7;++i){if(!motion_[i])continue;bool active=i<4?water:temp;
            if(!active){if(!lv_obj_has_flag(motion_[i],LV_OBJ_FLAG_HIDDEN))lv_obj_add_flag(motion_[i],LV_OBJ_FLAG_HIDDEN);continue;}
            if(lv_obj_has_flag(motion_[i],LV_OBJ_FLAG_HIDDEN))lv_obj_clear_flag(motion_[i],LV_OBJ_FLAG_HIDDEN);
            const int t=int((now%4000u+unsigned(i)*920u)%4000u);int x=0,y=0;
            if(i<2){x=54;y=178-t*124/4000;}else if(i==2){x=179+t*63/4000;y=47;}else if(i==3){x=215+t*65/4000;y=139;}
            else{x=94+(i-4)*19;y=224-t*18/4000;}
            // LVGL invalidation only when the quantized display position changes.
            const int16_t px=x*BUSA_ASSET_W/296,py=y*BUSA_ASSET_H/244;
            if(lv_obj_get_x(motion_[i])!=px||lv_obj_get_y(motion_[i])!=py)lv_obj_set_pos(motion_[i],px,py);}
    }
    Hardware& hw_;DisplaySession& session_;Preferences prefs_;
    lv_disp_drv_t driver_{};lv_disp_draw_buf_t drawBuffer_{};lv_indev_drv_t input_{};
    lv_obj_t *body_=nullptr,*homeArt_=nullptr,*nav_=nullptr,*keyboard_=nullptr,*pageStatus_=nullptr,*resultLabel_=nullptr,*wifiList_=nullptr,*chart_=nullptr,*calMark_=nullptr;
    busa_keys::Cursor keyCursor_;KeyControl keyControls_[64]={};int keyCount_=0,keyFocus_=-1,keyConfirm_=-1;
    bool sectionEntered_=false;int volumeResetPending_=0;uint32_t volumeResetAt_=0;
    lv_obj_t* keyEdit_=nullptr;String keyOriginal_;bool keyDropdown_=false,displaySleeping_=false;uint16_t keyOriginalChoice_=0;
    int lastTapKey_=-1,tapMode_=0;size_t tapIndex_=0;uint32_t lastTapAt_=0,lastTestSeq_=0,testUntil_=0;lv_obj_t* testOverlay_=nullptr;
    lv_obj_t* clock_=nullptr;lv_obj_t* homeAlarm_=nullptr;lv_obj_t* homeTempFrames_[4]={};lv_obj_t* statusDots_[3]={};lv_obj_t* graphNotice_=nullptr,*graphUnit_=nullptr;lv_obj_t* graphLegend_[4]={};lv_obj_t* graphPlots_[4]={};lv_obj_t* graphY_[4][4]={};bool graphDirty_=false;
    lv_obj_t* navButtons_[6]={};lv_obj_t* fields_[8]={};lv_obj_t* live_[16]={};lv_obj_t* motion_[7]={};lv_chart_series_t* series_[4]={};
    lv_img_dsc_t art_{},navArt_[6]{};uint8_t* asset_=nullptr;
    lv_obj_t *calcNotes_=nullptr,*touchModal_=nullptr,*touchTitle_=nullptr,*touchEditor_=nullptr,*touchTarget_=nullptr,*pageCounter_=nullptr;String pageContent_;unsigned pageOffset_=0,pageLines_=5;
    busa_touch::Transform transform_{};busa_touch::Point raw_[3]{},screen_[3]{};
    int diagnosticTab_=-1,diagQueuedAction_=0;bool diagReadDue_=false,diagDataAvailable_=false;uint32_t lastDiagRead_=0;
    bool collectionConfig_=true;
    bool calibrationValid_=false,calibrating_=false,held_=false,wasConnected_=false,waiting_=false,scanPending_=false,frameOpen_=false,awaitRelease_=false,formValid_=false;
    int calIndex_=0,calSamples_=0,sumX_=0,sumY_=0,page_=0,sub_=-1,pendingPage_=0,pendingSub_=-1,graphKind_=0,calcMode_=0;
    static constexpr int graphMinutes_=5;
    uint32_t lastCalibrationRead_=0;
    bool themeSynced_=false;uint8_t theme_=2,requestedTheme_=2;uint32_t lastTick_=0,lastAnimation_=0,revision_=0,lastScan_=0,frameStart_=0,lastGraph_=0,viewGeneration_=0,pendingGeneration_=0;
    bool geometryExpanded_=true,geometryReadAttempted_=false;
    Route pendingRoute_=Route::wifiScan;String networks_[32];unsigned networkCount_=0;String calcInput_[4][5];
};
constexpr uint32_t Interface::colors_[4];
}
