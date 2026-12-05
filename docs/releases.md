# Release checklist / 版本发布说明

[Home](../README.md) · [中文主页](../README.zh-CN.md) · [Changelog](../CHANGELOG.md)

## English

For each formal release, record the following in the release notes and link the matching [validation record](validation.md#english).

- Tag and exact Git commit.
- Tool versions and host environment actually exercised for each workflow.
- Cases, configuration references, expected outputs, and the evidence from each completed run.
- Changes to interfaces, configuration, output paths or summary fields that affect existing users.
- Tests with pass, fail, and skip counts, plus known limits and verification still pending.

Use the paper-reproduction label only for a release with case-specific evidence for the claimed experiments. `Unreleased` in the changelog records work pending a formal release.

## 中文

每次正式发布时，在发布说明中填写以下信息，并链接对应的[验证记录](validation.md#中文)。

- 版本标签和准确的 Git 提交号。
- 两条路线各自实测的软件版本及运行环境。
- 复现工况、配置入口、预期输出和每次实跑的证据。
- 影响已有用户的接口、配置、输出路径或摘要字段变化。
- 测试通过、失败及跳过数，已知限制和待验证事项。

论文复现标签应有其声明覆盖的各工况验证证据。变更日志中的 `Unreleased` 用于记录待正式发布的修改。
