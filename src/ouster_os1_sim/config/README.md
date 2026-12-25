# OS1-128 标定与安装遮挡

`os1_128.csv` 从本车保存的传感器元数据提取 128 个通道的角度、错位列数和光束原点，未保留序列号和网络设置。每帧 1024 列，10 Hz，单回波配置 RNG19_RFL8_SIG16_NIR16。正方向和量程定义见 [Ouster 坐标公式](https://static.ouster.dev/sensor-docs/image_route1/image_route3/sensor_data/sensor-data.html)。

`soy_body.csv` 由 `ranger_upper_self_filter/data/body_returns.xyz` 逆算得到。对每个点迭代求解最接近的线号和编码器列号，保留射线垂距小于 0.01 毫米且与默认安装位置一致的 6,875 个首回波。最后一列是从光束起点到车身的射线距离（米）。其他底盘或安装位应关闭 soy_mask 或重新计算此表。

以上为 Rev6。Rev8 使用独立的 `rev8_128.csv` 与 `rev8_body.csv`，见 [Rev8 说明](../REV8.md)。
