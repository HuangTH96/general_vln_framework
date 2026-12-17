# 说明
在`vln-dev` 根目录运行以下测试：
```bash
python tests/flight_check.py FlightCheck.test_1_hover -v          # 只测悬停
python tests/flight_check.py FlightCheck.test_2_forward -v        # 只测前进
python tests/flight_check.py FlightCheck.test_2_forward FlightCheck.test_4_left -v   # 指定多个
python tests/flight_check.py -k turn -v                           # 按名字关键字筛选（这里会选中左转和右转）
python tests/flight_check.py -v                                   # 不指定就是全部运行
```