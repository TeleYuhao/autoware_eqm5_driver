float32 x                   # 局部横坐标x,cm
float32 y                   # 局部纵坐标y,cm
float64 gx                  # 经度   
float64 gy                  # 纬度
uint8 roadtype              # 道路属性
float32 speed               # 速度       m/s
float32 a                   # 加速度     m/s^2
float32 jerk                # 冲击度 nan     m/s^3
uint8 lanetype              # 车道属性
uint8 turnlight             # 转向灯
uint8 mergelanetype         # 并道属性
uint8 sensorlanetype        # nan
float32 heading             # 航向角   deg
float32 curvature           # 道路曲率
float32 dkappa              # 曲率的一阶导数 nan
float32 ddkappa             # 曲率的二阶导数 nan
float32 leftsearchdis       # nan
float32 rightsearchdis      # nan
float64 s                   # frenet坐标下s
float32 sideroadwidth       # 到车道边界距离
float32 lanewidth           # 车道宽
float32 leftlanewidth       # 左车道宽
float32 rightlanewidth      # 右车道宽
float32 relativetime        # nan
uint8 laneswitch            # 换道标志位,0-canot/1-both/2-left/3-right
uint8 laneborrow            # 借道标志位,0-canot/1-both/2-left/3-right
uint8 lanenum               # 车道总数
uint8 lanesite              # 所在车道数
