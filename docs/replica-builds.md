# 复刻版配套驱动 / Replica companion driver builds

这个分支是 [microduck-replica](https://github.com/fanhao375/microduck-replica) 公开软件里
「配套驱动」（robotd、padd、mediad 等原生程序）的源码，建在 Pollen Robotics 官方
`daemon-v0.21.1` / `daemon-v0.23.2` 之上（Apache-2.0）。

This branch holds the source of the native "companion driver" (robotd, padd, mediad, ...)
installed by the public microduck-replica software, on top of Pollen Robotics' official
`daemon-v0.21.1` / `daemon-v0.23.2` (Apache-2.0).

## 版本对照 / Version map

Studio 的「配套驱动」页面和 `controller_bundle.py` 里写的是整理前的源码提交号。
那些提交号在这里找不到，按下表对应到本仓库的提交和 tag：

The Studio app and `controller_bundle.py` name the source commit as it was before this
history was tidied up. Those ids do not exist here; use this table instead.

| 公版软件 / Public software | 配套驱动 / Driver | 中控里写的提交 / Commit named in Studio | 本仓库提交 / Commit here | Tag |
| --- | --- | --- | --- | --- |
| 2026.12.3 | control.60（官方 0.21.1） | `4334c533` | `d2357444` | `replica-control.60` |
| 测试包 2026.12.4-rt0232.1 | control.61（官方 0.23.2） | `2136e50b` | `9f71291d` | `replica-control.61` |
| 测试包 2026.12.4-rt0232.2 / .3；12.8、12.9 里的 autod / mapd / tofd / btd | control.62 | `7eb719bd` | `f7ff66ad` | `replica-control.62` |
| 2026.12.8 | control.66 | `898e996f` | `288ad1a9` | `replica-control.66` |
| 2026.12.9 准备期间 / during 2026.12.9 work | control.68 | `19116235` | `3a1bfaea` | `replica-control.68` |
| 2026.12.9 | control.69 | `79e1cb80` | `4d60c300` | `replica-control.69` |

每个提交的文件和编出已发布二进制的那份源码逐字节相同，唯一的区别是
`duck-control/tests/fixtures/MIGRATION-PROVENANCE.md` 里一行本机路径改成了仓库名
（只影响说明文字，不进二进制）。

Each commit here has the same files, byte for byte, as the tree the released binaries were
built from, except one line of `duck-control/tests/fixtures/MIGRATION-PROVENANCE.md`, where a
local path became the repository's name (documentation only, not compiled in).

2026.12.2 及更早的公版软件用的是 control.48，不在这个分支上。

Public software 2026.12.2 and older used control.48, which is not on this branch.

## 许可 / Licenses

- 代码沿用官方仓库的 Apache-2.0（见 `LICENSE`），复刻版改动的文件头里有说明。
- `policies/`、`packaging/`、`test-data/` 等目录里的模型和数据只给离线测试用，不编进程序；
  它们的来源和各自的许可写在 `duck-control/tests/fixtures/MIGRATION-PROVENANCE.md`、
  `policies/LICENSE`、`packaging/LICENSE` 里。

- Code: Apache-2.0 as upstream (`LICENSE`); replica changes are noted in file headers.
- Models and data under `policies/`, `packaging/`, `test-data/` are offline test fixtures,
  not compiled in; their sources and licenses are in
  `duck-control/tests/fixtures/MIGRATION-PROVENANCE.md`, `policies/LICENSE` and
  `packaging/LICENSE`.
