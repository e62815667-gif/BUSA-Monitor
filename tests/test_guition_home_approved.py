"""Owner-approved home composition and live presentation contract."""
from pathlib import Path
import re

root = Path(__file__).resolve().parents[1]
source = (root / 'firmware/BUSA_Display_N4R8/BUSA_TouchUI.h').read_text()
home = source[source.index('    void home(){'):source.index('    lv_obj_t* statusLabel(')]
refresh = source[source.index('    void refresh(){'):source.index('    void animate(')]
assert 'homeMetrics(scene)' in home, 'metrics must share the scene as two side stacks'
assert 'auto* m=plain(body_' not in home, 'the old bottom metrics bar occupies illustration space'
assert 'TOP+8' in home, 'art must start below the header'
assert 'homeReading' in refresh, 'side values need their own fitted numeric presentation'
for index, key in ((9, 'total_l_estimate'), (10, 'ml_per_min'), (11, 'total_ml')):
    assert re.search(r'homeReading\(live_\[' + str(index) + r'\].*' + key + r'.*,1\)', refresh)
assert 'homeReading(live_[8]' in refresh and 'fmt(rate.as<double>()*60)' in refresh
assert 'busa_font_value' in source and 'busa_font_small' in source
assert 'clock_,page_==0?&busa_font:&busa_font_nav' in source
assert 'SERIAL_8N1' in (root / 'firmware/BUSA_Display_N4R8/BUSA_DisplaySession.h').read_text()
# Owner authorized the temporary 115200 recovery pair on 30 November.
assert 'baud=115200' in (root / 'firmware/common/src/BUSA_DisplayProtocol.h').read_text()
print('PASS approved home stacks, live decimal presentation, header and preserved UART')
