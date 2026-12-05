# AGENTS

## 内存/字符串操作规则

- 不要在本子工程内新增对 `memcpy` / `memmove` / `memset` / `memcmp` / `strcpy` / `strncpy` / `strcat` / `strlen` / `strcmp` / `strncmp` / `strstr` 等标准库内存或字符串操作函数的直接调用；C++ 侧的 `std::memcpy` 等同理。
- 需要拷贝、移动、清零、比较时，使用 `src/libopenimu_mem.h` 内封装的静态内联辅助函数（`libOpenIMU_memcpy` / `libOpenIMU_memmove` / `libOpenIMU_memset` / `libOpenIMU_strcpy` / `libOpenIMU_strlen` / `libOpenIMU_strcmp` / `libOpenIMU_strncmp` / `libOpenIMU_strstr`），或显式循环，并显式处理长度、类型和边界；辅助函数均为普通循环实现、可重入。
- 本规则适用于新增/手写代码。存量库代码中的历史调用已改为上述安全辅助函数；如后续继续改造，请在 `third_party/libOpenIMU` 子模块仓库内单独评估并提交，避免与本工程上游同步冲突。
- `snprintf` / `printf`（格式化输出）与 `malloc` / `free`（初始化期临时缓冲）不在禁令范围内。
