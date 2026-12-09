"""HTTP library lifecycle. Creates/trashes its own imported copy; no motion calls."""
import base64
import json
import time
import urllib.request
import urllib.error
import sys

base=sys.argv[1] if len(sys.argv)>1 else 'http://127.0.0.1:8088'

def state():return json.load(urllib.request.urlopen(base+'/api/state',timeout=10))
def call(route,data):
    request=urllib.request.Request(base+'/api/'+route,data=json.dumps(data).encode(),headers={'Content-Type':'application/json','X-Hongtu-Client':'web-v1'})
    return json.load(urllib.request.urlopen(request,timeout=15))
def wait(result):
    if 'job' not in result:return result
    for _ in range(120):
        job=state()['workspace']['job']
        if job and job['id']==result['job'] and job['status']!='running':
            if job['status']=='failed':raise AssertionError(job['message'])
            return job.get('result')
        time.sleep(.2)
    raise AssertionError('HTTP map job timed out')

s=state();original=s['workspace']['selected']['manifest']['id'];created=None
assert s['workspace']['mode']!='mapping','Stop mapping before library lifecycle test'
assert not s['control']['enabled'],'Motion must be disabled during library test'
try:
    data=urllib.request.urlopen(base+'/api/library/export?id='+original,timeout=15).read()
    imported=wait(call('library/import',dict(data=base64.b64encode(data).decode(),format='zip')));created=imported['id']
    for _ in range(40):
        preview_state=state()
        if (preview_state.get('cloud') or {}).get('map_id')==created:break
        time.sleep(.2)
    assert preview_state['cloud']['map_id']==created,'Selected map preview did not load'
    assert preview_state['cloud']['count']>0
    item=state()['workspace']['selected'];v=item['version'];imported_annotations=item['annotations']
    call('annotations/points',dict(map_id=created,version=v,name='验收点位',type='waypoint',x=.2,y=.3,yaw=.4))
    item=state()['workspace']['selected'];assert any(p['name']=='验收点位' for p in item['annotations']['points'])
    call('annotations/zones',dict(map_id=created,version=item['version'],name='验收禁行区',type='keepout',vertices=[[5,5],[6,5],[6,6],[5,6]]))
    item=state()['workspace']['selected'];assert any(z['name']=='验收禁行区' and z['type']=='keepout' for z in item['annotations']['zones'])
    edit=dict(map_id=created,version=item['version'],vertices=[[-20,-20],[20,-20],[20,20],[-20,20]],min_z=.4,max_z=100,mode='erase')
    preview=wait(call('edit/preview',edit));assert preview['after']>30
    edited=wait(call('edit/save',edit));assert edited['version']==item['version']+1
    restored=wait(call('library/restore',dict(map_id=created,revision=1)));assert restored['version']>edited['version']
    assert state()['workspace']['selected']['annotations']==imported_annotations
    print('PASS HTTP: export/import, map selection, named point, polygon zone, edit preview, immutable edit, revision restoration. No navigation or SDK commands sent.')
finally:
    if created:call('library/trash',dict(map_id=created))
    call('library/select',dict(map_id=original))
