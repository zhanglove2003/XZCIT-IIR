import json, time, shlex, urllib.request
from pathlib import Path
values={}
for line in Path('/home/orangepi/.config/iir/wp5.env').read_text().splitlines():
    if '=' in line and not line.lstrip().startswith('#'):
        k,v=line.removeprefix('export ').split('=',1)
        parts=shlex.split(v)
        values[k]=parts[0] if parts else ''
token=values.get('IIR_ADMIN_TOKEN') or values.get('IIR_OTA_ADMIN_TOKEN')
assert token, 'ADMIN_TOKEN_NOT_CONFIGURED'
records=[]
for index in range(30):
    started=time.monotonic()
    request=urllib.request.Request('http://127.0.0.1:8089/api/inspection/capture',data=json.dumps({'inspection_point':f'wp4-static-perf-{index+1:02d}','source':'manual','archive':True}).encode(),headers={'Authorization':'Bearer '+token,'Content-Type':'application/json'})
    with urllib.request.urlopen(request,timeout=15) as response:
        record=json.load(response)
    record['http_elapsed_ms']=(time.monotonic()-started)*1000
    record['thermal_mC']={p.name:int((p/'temp').read_text()) for p in Path('/sys/class/thermal').glob('thermal_zone*')}
    records.append(record)
    print(json.dumps(record,ensure_ascii=False),flush=True)
Path('/tmp/wp4-static-30.json').write_text(json.dumps(records,ensure_ascii=False,indent=2)+'\n')
