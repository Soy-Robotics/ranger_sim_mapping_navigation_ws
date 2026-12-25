from pathlib import Path
from PIL import Image, ImageDraw, ImageFilter
import ast, math, sys, yaml
root=Path(__file__).resolve().parents[1]
source=(root/'src/ranger_gazebo/ranger_gazebo/tour.py').read_text()
stops=next(ast.literal_eval(node.value) for node in ast.parse(source).body if isinstance(node,ast.Assign) and node.targets[0].id=='STOPS')
for name in sys.argv[1:]:
    path=root/'maps'/f'{name}_2d'/f'{name}.yaml'
    meta=yaml.safe_load(path.read_text())
    x0,y0,_=meta['origin']
    res=meta['resolution']
    image=Image.open(path.parent/meta['image']).convert('L')
    # Conservative 0.5 m square clearance inside the known ring bounds.
    r=math.ceil(.48/res)
    cells=image.filter(ImageFilter.MinFilter(2*r+1))
    def pixel(x,y):
        return (int((x-x0)/res),image.height-1-int((y-y0)/res))
    start=pixel(-.21,0)
    assert cells.getpixel(start)>240, 'Spawn is occupied'
    ImageDraw.floodfill(cells,start,110)
    reached=[i+1 for i,(x,y,_) in enumerate(stops) if cells.getpixel(pixel(x,y))==110]
    print(name,image.size,'reachable from spawn with clearance:',reached)
    assert len(reached)==len(stops)
