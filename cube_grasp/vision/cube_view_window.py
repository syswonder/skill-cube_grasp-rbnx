# SPDX-License-Identifier: MulanPSL-2.0
"""Live-view window process, started by cube_view.CubeView.

Reads one JSON frame per line from stdin (jpeg base64, cubes, note, fps) and
shows it until stdin closes, the window is closed, or q / Esc is pressed.
Only this process touches the OpenCV window, from its main thread."""
import base64,json,os,sys
import cv2
import numpy as np
from . import cube_view

NAME='D1 cubes (q to stop)'

if not os.environ.get('DISPLAY'):
    sys.exit('no desktop display (DISPLAY is unset)')
cv2.namedWindow(NAME,cv2.WINDOW_AUTOSIZE)
for line in sys.stdin:
    frame=json.loads(line)
    image=np.zeros((480,640,3),np.uint8)
    if frame['jpeg']:
        image=cv2.imdecode(np.frombuffer(base64.b64decode(frame['jpeg']),np.uint8),cv2.IMREAD_COLOR)
    cv2.imshow(NAME,cube_view.render(image,{'cubes':frame['cubes']},frame['note'],frame['fps']))
    quit=cv2.waitKey(1)&0xff in (27,ord('q'))
    try: closed=cv2.getWindowProperty(NAME,cv2.WND_PROP_VISIBLE)==0.
    except cv2.error: closed=True
    if quit or closed: break
cv2.destroyAllWindows()
