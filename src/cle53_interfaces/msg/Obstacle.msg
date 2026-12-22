# 라이다로 찾은 물체 하나. 좌표: x = 오른쪽(+), y = 앞범퍼에서 앞쪽(+), 단위 m
float32 x_min
float32 x_max
float32 y_min
float32 y_max
int32 points
# 물체 표면의 점(최대 20개). 곡선에서 어느 차로를 막는지 정확히 보려고 함께 보냄
float32[] xs
float32[] ys
