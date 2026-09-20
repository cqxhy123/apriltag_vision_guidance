#pragma once

#include <string>

// 路径解析——本项目把「仓库资源」与「本机运行期数据」分得很清，两者的解析规则
// **相反**，不要混用：

// 资源路径（仓库里随代码演进、每个副本内容都该一样的文件：config/tag_config.txt 等）。
//   1) exe 目录优先  2) 其次当前工作目录（方便从源目录直接跑构建产物）
//   3) 都不存在时返回 exe 相对路径，由调用方决定怎么报错。
// 注意：post-build 会用源目录的 config/ **无条件覆盖** exe 旁那份，所以 config 的
// 权威在源目录 —— 别手编 exe 旁的 config/*.txt，下次构建就被抹掉。
std::string resolvePath(const std::string& relative);

// 运行期数据路径（本机产生、跨机器无意义的文件：calibration/、output/csv 等）。
//   **只认 exe 旁**，绝不回退 CWD。返回值不保证已存在，调用方用 create_directories 自建。
// 为什么必须与资源路径分开：运行期数据只有一份真身。CWD 回退会让「从 build_qt 启动」
// 把数据写到 build_qt/xxx、「从源目录启动」写到源目录/xxx —— 同一份数据分裂成多处
// （实测发生过：CSV 日志分落在 build_qt/output/csv 与 exe 旁两处且旧的永不被清理；
// 标定文件在源目录与 exe 旁各一份）。
std::string resolveRuntimePath(const std::string& relative);
