"""Exercise the shipped local UI at phone and landscape viewport sizes."""
from pathlib import Path
import copy,json,os,shutil
from playwright.sync_api import sync_playwright
root=Path(__file__).resolve().parents[1]
source=(root/'firmware/BUSA_1M_WIFI_3v_GOOGLE/BUSA_Main.h').read_text()
html=source.split('R"HTMLBUSA(',1)[1].split(')HTMLBUSA"',1)[0]
base=json.loads((root/'tests/fixtures/ui10-status.json').read_text())
base['collection']={'sensor_present':True,'ml_per_min':1234.5,'total_ml':123456.7,'duration_ms':3600000}
base['water'].update(calibrated=True,total_l_estimate=1234.56)
base['sound_alerts']['channels'][3]['sound_on']=False
with sync_playwright() as p:
    browser=p.webkit.launch() if os.environ.get('BUSA_TEST_BROWSER')=='webkit' else p.chromium.launch(executable_path=shutil.which('chromium'),args=['--no-sandbox'])
    for width,height in [(320,568),(375,600),(390,636),(390,780),(430,932),(844,390)]:
        fixture=copy.deepcopy(base);errors=[]
        page=browser.new_page(viewport={'width':width,'height':height},locale='ru-RU')
        page.on('pageerror',lambda e:errors.append(str(e)))
        # Offline fixture: inline the original assets and replace only network responses.
        fixture_script='<script>window.fixture='+json.dumps(fixture)+';window.fetch=async (url)=>{const u=String(url).split("?")[0];return new Response(JSON.stringify(u==="/api/status"?window.fixture:u==="/api/web-events"?{boot_id:1,events:[]}:{}),{status:u==="/api/status"||u==="/api/web-events"?200:503,headers:{"Content-Type":"application/json"}})};</script>'
        page.set_content(html.replace('</head>',fixture_script+'</head>',1).replace('<link rel="stylesheet" href="/calculator.css?v=CALC1">','<style>'+(root/'calculator.css').read_text()+'</style>').replace('<script src="/calculator.js?v=CALC1"></script>','<script>'+(root/'calculator.js').read_text()+'</script>'))
        page.wait_for_function('connected&&!pollBusy&&document.documentElement.dataset.viewportReady==="1"')
        page.wait_for_timeout(120)
        def rect(sel):return page.locator(sel).bounding_box()
        assert page.locator('#clockDisplay').is_hidden()
        title=rect('.headerRow h1');network=rect('.netIndicators');head=rect('.appHeader')
        assert abs(title['y']+title['height']/2-network['y']-network['height']/2)<=2,(width,height,title,network)
        assert title['x']+title['width']<=network['x']+1 and network['x']+network['width']<=head['x']+head['width']+1,(width,height,title,network,head)
        assert page.locator('.holoMetric>span').all_inner_texts()==['Расход','Объём','Отбор','Собрано']
        cells=page.locator('.holoMetric').evaluate_all('(es)=>es.map(e=>{const r=e.getBoundingClientRect(),b=e.querySelector("b");return {x:r.x,y:r.y,w:r.width,h:r.height,scroll:e.scrollWidth,client:e.clientWidth,font:parseFloat(getComputedStyle(b).fontSize),value:b.innerText}})')
        assert all(c['scroll']<=c['client']+1 and c['font']>=14 and c['value'] for c in cells),(width,height,cells)
        if width<600:
            assert cells[0]['y']==cells[1]['y'] and cells[2]['y']==cells[3]['y'] and cells[2]['y']>cells[0]['y'],cells
        else:assert len({c['y'] for c in cells})==1,cells
        for alarm in [False,True]:
            page.evaluate('(alarm)=>window.fixture.sound_alerts.channels[3].sound_on=alarm',alarm)
            page.evaluate('update()');page.wait_for_timeout(100)
            stage=rect('#rigArtStage');status=rect('.busaApprovedStatus003');metrics=rect('.holoMetrics');nav=rect('.appTabs');heater=rect('.busaStatusHeater');valve=rect('.busaStatusValve')
            assert stage['y']+stage['height']<=status['y']+1,(width,height,stage,status)
            assert abs(heater['y']-valve['y'])<=1,(width,height,heater,valve)
            assert status['y']+status['height']<=metrics['y']+1 and metrics['y']+metrics['height']<=nav['y']+1,(width,height,status,metrics,nav)
            assert page.locator('.busaApprovedAlarm003').is_visible()==alarm
            assert page.locator('.busaStatusHeater').inner_text()==('ТЭН откл.' if alarm else 'ТЭН вкл.')
        assert not errors,errors
        assert not page.evaluate('document.documentElement.scrollWidth>innerWidth+1||scrollY')
        if width==390 and height==780:
            page.evaluate('window.fixture.sound_alerts.channels[3].sound_on=false');page.evaluate('update()');page.wait_for_timeout(100)
            page.screenshot(path=os.environ.get('BUSA_MOBILE_PREVIEW','/tmp/busa_mobile_preview.png'),animations='disabled')
        page.close()
    browser.close()
print('PASS local layout: six viewport sizes, one-row title/network, hidden clock, readable metrics, aligned status outside artwork, normal/alarm states')
