# 票 30: camera_info 降频/latch——wontfix 候选（方向天然危险）

- created: 2026-11-12
- status: wontfix 候选（判定依据见下）
- labels: wontfix
- 来源: 相机驱动性能盘点（2026-11-12，拉取车端 1064e9b..cb8cba2 后重新定榜）

**现状：** camera_info 与图像同戳同发（发布器 Publisher 内先 info 后
image，同 header.stamp），7 路 × 10Hz。

**为什么不做：** Autoware 感知消费侧按 image↔camera_info message_filters
同步对齐——降频/latch 直接破坏帧对齐，检测链失配。收益仅几 KB/s
（camera_info 体量小），风险收益比完全不成立。盘点时曾识别为"小带宽
收益"项，对账消费方语义后判死。

**重开触发条件：** 仅当消费方切换为"启动时读一次静态 calib"模式时才
可能成立——届时也应由消费方主导，驱动侧不发起。

## Comments

**2026-11-12 立票收口：** 相机驱动性能盘点会话产出。判死理由留档，防
后续会话再次把此项捞回清单。
