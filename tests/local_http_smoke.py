"""Run the HTTP lifecycle smoke against a temporary local, ROS-free fixture."""
import collections
import io
import urllib.request
import urllib.error
from http.client import HTTPResponse
from urllib.parse import urlsplit
from unittest.mock import patch
from pathlib import Path
import runpy
import sys
import tempfile
import threading
import time
from types import SimpleNamespace

sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from control import Control
from library import write_pcd
from map_utils import occupied_cells
from server import App,handler
from workspace import Workspace


def main():
    with tempfile.TemporaryDirectory() as root:
        source=Path(root)/'source.pcd'
        write_pcd(source,[(x/10,y/10,z) for x in range(12) for y in range(12) for z in (0,.5)])
        app=App.__new__(App)
        app.args=SimpleNamespace(demo=False,allowed_host=['127.0.0.1','localhost'])
        app.lock=threading.RLock();app.control=Control();app.children={};app.events=collections.deque(maxlen=40)
        app.closing=False;app.pcd_path=str(source);app.preview_generation=0
        app.map_meta=app.map_png=app.view_meta=app.view_png=app.cloud_meta=app.cloud_data=app.target=None
        app.map_version=app.cloud_version=0;app.map_at=0;app.cells=[]
        app.workspace=Workspace(app,root)
        app.bridge=SimpleNamespace(pose=None,pose_at=0,localized=False,master=False,ready=False,planner=False,adapter=False,
            adapter_error=None,lidar_at=0,legacy_controller=False,path=[],local_path=[],nav_status='idle',nav_text='fixture',
            reloc_pending=False,error=None,navigation_ready=lambda:False,quality_state=lambda:{},stop=lambda *a:None)
        preview=threading.Thread(target=app.load_preview,daemon=True);preview.start()
        # The sandbox prohibits bind(). Feed HTTP wire bytes through the real
        # handler and HTTPResponse parser, without replacing application routes.
        class Socket:
            def __init__(self,wire):self.input=io.BytesIO(wire);self.output=bytearray()
            def makefile(self,*args):return self.input
            def sendall(self,data):self.output.extend(data)
        def urlopen(request,timeout=None):
            if isinstance(request,str):request=urllib.request.Request(request)
            path=urlsplit(request.full_url).path
            query=urlsplit(request.full_url).query
            if query:path+='?'+query
            body=request.data or b''
            headers=dict(request.header_items(),Host='127.0.0.1',Connection='close')
            if body:headers['Content-Length']=str(len(body))
            wire=(request.get_method()+' '+path+' HTTP/1.1\r\n'+''.join(k+': '+v+'\r\n' for k,v in headers.items())+'\r\n').encode()+body
            sock=Socket(wire);handler(app)(sock,('127.0.0.1',0),SimpleNamespace())
            response=HTTPResponse(Socket(bytes(sock.output)));response.begin()
            if response.status>=400:raise urllib.error.HTTPError(request.full_url,response.status,response.reason,response.headers,response)
            return response
        original=sys.argv
        try:
            sys.argv=['http_library_smoke.py','http://127.0.0.1']
            with patch('urllib.request.urlopen',urlopen):
                runpy.run_path(str(Path(__file__).parent/'http_library_smoke.py'),run_name='__main__')
                with urlopen('http://127.0.0.1/heartbeat-worker.js') as response:
                    assert response.status==200
                    assert "worker-src 'self'" in response.headers['Content-Security-Policy']
                    assert b"fetch('/api/heartbeat'" in response.read()
                app.closing=True;preview.join(3)
                app.map_meta=dict(frame='map',width=40,height=40,resolution=.1,origin=dict(x=0,y=0,yaw=0))
                app.cells=[0]*1600;app.cells[10]=100;app.map_version+=1
                version=app.map_version
                with patch('server.occupied_cells',wraps=occupied_cells) as extract:
                    for _ in range(2):
                        result=__import__('json').load(urlopen('http://127.0.0.1/api/obstacles.json?v='+str(version)))
                        assert result['version']==version and result['cells']==[[1.05,.05]]
                    assert extract.call_count==1
                    try:urlopen('http://127.0.0.1/api/obstacles.json?v='+str(version-1))
                    except urllib.error.HTTPError as error:assert error.code==409
                    else:raise AssertionError('stale obstacle version accepted')
                selected=app.workspace.selected()
                # Exercise the panel's new alias with height overrides through
                # the same real handler; prior lifecycle keeps edit/save covered.
                request=urllib.request.Request('http://127.0.0.1/api/edit/apply',data=__import__('json').dumps(dict(
                    map_id=selected['manifest']['id'],version=selected['version'],vertices=[[10,10],[11,10],[11,11],[10,11]],
                    min_z=-1,max_z=1,mode='erase',obstacle_min_z=-.05,obstacle_max_z=.1)).encode(),
                    headers={'Content-Type':'application/json','X-Hongtu-Client':'web-v1'})
                assert urlopen(request).status==200
                deadline=time.monotonic()+3
                while app.workspace.job['status']=='running' and time.monotonic()<deadline:time.sleep(.01)
                assert app.workspace.job['status']=='done',app.workspace.job
                assert app.workspace.library.manifest(selected['manifest']['id'])['obstacle_projection']['mode']=='manual'
                print('PASS HTTP: obstacle version validation/cache and edit/apply height overrides.')
        finally:
            sys.argv=original;app.closing=True;preview.join(3)



if __name__=='__main__':main()
