import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/vono/Área de trabalho/Inteli/ponderadas/contorno_turtlesim/turtle_draw_ws/install/turtle_draw'
