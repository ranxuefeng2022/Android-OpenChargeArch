# hm_charger 纯函数单测(宿主机, 无内核树要求)
#
# 动机(设计评审 D8): 温控查表/泵折算/前馈公式错一位就是 1000 倍
# 事故, 而框架本机无内核树编不了模块——把纯逻辑收进 hm_math.h 后,
# 这里用宿主机 cc 做回归门: 改公式/改表先 make check 再上机。
#
# 用法: make check
CC ?= cc
CFLAGS ?= -Wall -Wextra -Werror -O2 -std=c11

hm_math_test: hm_math_test.c ../hm-common/hm_math.h
	$(CC) $(CFLAGS) -I../hm-common -o $@ hm_math_test.c

hm_fchg_sm_test: hm_fchg_sm_test.c \
		../hm-fchg/hm_fchg_sm.c ../hm-fchg/hm_fchg_sm.h \
		../hm-common/hm_math.h ../hm-common/hm_chg_ctx.h \
		../hm-common/hm_cp.h
	$(CC) $(CFLAGS) -DHM_FCHG_SM_HOST -I../hm-common \
		-o $@ hm_fchg_sm_test.c ../hm-fchg/hm_fchg_sm.c

check: hm_math_test hm_fchg_sm_test
	./hm_math_test
	./hm_fchg_sm_test

clean:
	rm -f hm_math_test hm_fchg_sm_test

.PHONY: check clean
