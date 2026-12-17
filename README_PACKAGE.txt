RIG-Arm 纯板端人脸跟随固件
=========================
本分支的构建说明、语音命令和验收方法见 README_FACE_FOLLOW.md。
使用 ESP-IDF 5.5.3 环境中的 Python 运行 tools/build_arm_follow.py。
构建入口选择 RIG-Arm，并由组件管理器下载依赖。原厂 patches/gfx_anim.c
由 CMake 选用，无需覆盖组件管理器下载的源码。原厂改动说明见 CHANGES_ARM.md。
