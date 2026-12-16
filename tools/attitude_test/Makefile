# attitude.cpp の数学と異常系を PC 上で検証する。変更したら必ず実行すること。
CXXFLAGS = -std=c++17 -O2 -I. -I../..
COMMON = testclock.cpp ../../attitude.cpp
DEPS = ../../attitude.cpp ../../attitude.h ../../settings.h

all: test yaw_test dead_test lag_test ias_gamma_test wind_factor_test
	@echo "--- 協調旋回（旋回中のバンク復元）---" && ./test
	@echo "" && echo "--- 水平化・航跡ヨー・待機中の維持（GRV なし）---" && ./yaw_test
	@echo "" && echo "--- SCH16T 断線・未接続（安全側に倒れるか）---" && ./dead_test
	@echo "" && echo "--- GNSS 速度の遅れの補償 ---" && ./lag_test
	@echo "" && echo "--- 推定 IAS* の経路角補正 ---" && ./ias_gamma_test
	@echo "" && echo "--- 風の推定の気温・気圧補正（IAS* → TAS の係数）---" && ./wind_factor_test

test: main.cpp $(DEPS)
	g++ $(CXXFLAGS) -o test main.cpp $(COMMON)
yaw_test: yaw_test.cpp $(DEPS)
	g++ $(CXXFLAGS) -o yaw_test yaw_test.cpp $(COMMON)
dead_test: dead_test.cpp $(DEPS)
	g++ $(CXXFLAGS) -o dead_test dead_test.cpp $(COMMON)

lag_test: lag_test.cpp $(DEPS)
	g++ $(CXXFLAGS) -o lag_test lag_test.cpp $(COMMON)

ias_gamma_test: ias_gamma_test.cpp $(DEPS)
	g++ $(CXXFLAGS) -o ias_gamma_test ias_gamma_test.cpp $(COMMON)

wind_factor_test: wind_factor_test.cpp $(DEPS)
	g++ $(CXXFLAGS) -o wind_factor_test wind_factor_test.cpp $(COMMON)

clean:
	rm -f test yaw_test dead_test lag_test ias_gamma_test wind_factor_test
.PHONY: all clean
