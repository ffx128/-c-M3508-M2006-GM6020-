#ifndef MY_MAIN_H
#define MY_MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化：在 main 中外设初始化完成后调用一次 */
void setup(void);

/* 主循环：在 main 的 while(1) 中反复调用，必须非阻塞 */
void loop(void);

#ifdef __cplusplus
}
#endif

#endif /* MY_MAIN_H */
