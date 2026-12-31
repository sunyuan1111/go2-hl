"""Private LAN replay and bounded on-demand MuJoCo trials. No hardware routes."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit,parse_qs
from ipaddress import ip_address,ip_network
import json,threading,mimetypes,shutil,os,math
from replay import simulate,mj
import courses,avoid_web

root=Path(__file__).resolve().parent/'web'
files={'/'+str(p.relative_to(root)):p for p in root.rglob('*')
       if p.is_file() and p.resolve().is_relative_to(root) and p.suffix in {'.js','.bin','.css','.json','.html','.LICENSE'}}
files['/']=files['/index.html']
host=os.getenv('VIEW_HOST','127.0.0.1')
lan=ip_network(os.getenv('VIEW_NET','127.0.0.0/8'))
port=int(os.getenv('VIEW_PORT','8765'))
slots=threading.BoundedSemaphore(2)
model=mj.MjModel.from_xml_path('model/scene_flat.xml')

def arguments(query):
    if len(query)>200:raise ValueError()
    args=parse_qs(query,strict_parsing=True,max_num_fields=6)
    policy=args['policy'][0]
    if policy not in ('flat','robust','reflex','ablated'):raise ValueError()
    def param(key,low,high):
        v=float(args[key][0])
        if not low<=v<=high:raise ValueError()
        return v
    f=param('force',0,300)
    direction=math.radians(param('angle',-180,180))
    t=param('time',1,6.3)
    delay=round(param('delay',0,40)/2)
    return policy,[param('mu',.1,1.5),f*math.cos(direction),f*math.sin(direction),t,delay,0.,0.]

class Handler(BaseHTTPRequestHandler):
    def experiment(self,query,path):
        module={"/course":courses,"/avoid":avoid_web}.get(path)
        try:
            args=(module.arguments if module else arguments)(query)
        except (KeyError,ValueError):
            return self.send_error(400)
        if not slots.acquire(False):return self.send_error(429)
        try:
            meta,data=(module.simulate if module else simulate)(model,*args)
        except Exception:
            return self.send_error(500)
        finally:
            slots.release()
        self.send_response(200)
        self.send_header('Content-Type','application/octet-stream')
        self.send_header('Content-Length',str(len(data)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Trial',json.dumps(meta,allow_nan=False))
        self.end_headers()
        self.wfile.write(data)
    def do_GET(self):
        if ip_address(self.client_address[0]) not in lan:return self.send_error(403)
        url=urlsplit(self.path)
        if url.path in ('/courses','/avoid-list'):
            data=json.dumps(courses.listing() if url.path=="/courses" else avoid_web.summary()).encode()
            self.send_response(200)
            self.send_header('Content-Type','application/json')
            self.send_header('Content-Length',str(len(data)))
            self.end_headers()
            if self.command!='HEAD':self.wfile.write(data)
            return
        if url.path in ('/trial','/course','/avoid') and self.command=='GET':
            return self.experiment(url.query,url.path)
        path=files.get(url.path)
        if not path:return self.send_error(404)
        with path.open('rb') as f:
            self.send_response(200)
            self.send_header('Content-Type',mimetypes.guess_type(path)[0] or 'application/octet-stream')
            self.send_header('Content-Length',str(path.stat().st_size))
            self.send_header('Cache-Control','no-cache')
            self.send_header('X-Content-Type-Options','nosniff')
            self.end_headers()
            if self.command!='HEAD':shutil.copyfileobj(f,self.wfile)
    do_HEAD=do_GET
if __name__=='__main__':
    ThreadingHTTPServer((host,port),Handler).serve_forever()
