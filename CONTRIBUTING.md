# Contributing to Tawami

Thanks for your interest in Tawami! This is an early-stage experimental project, and you are always welcome to fork it and experiment freely.

If you would like to submit a Pull Request (PR) back to the main repository, please follow the guidelines below so reviews stay manageable and the codebase stays maintainable.

[中文指南](#中文指南) · [Report a bug / 报告问题](https://github.com/myoozy/tawami-mod/issues/new?template=bug_report.md) · [Propose a feature / 提议功能](https://github.com/myoozy/tawami-mod/issues/new?template=feature_request.md)

English and Chinese are both welcome. Pick either language for issues and PRs.

## Before You Start

- **Bug fixes & small improvements:** feel free to open a PR directly.
- **New features or architectural changes** (e.g., physics solver, rendering pipeline, shader/fallback paths, multiplayer/network protocol): **open an Issue first** to discuss the design and confirm it fits the project direction before writing code.

Search existing issues and check the latest `main` first. For a proposal, describe the problem, the smallest useful change and how you would test it. Wait for maintainer agreement on scope before starting work intended for upstream. Experiments on your fork are always welcome.

## First PR / 第一次提交 PR

Clone your fork first. With a clean working tree, add the original repository as `upstream` once. Skip the first command if already configured. For each new change, fetch and create a fresh branch with a descriptive name.

先克隆自己的 fork，确认工作区干净。第一行把原仓库设为 `upstream`，已设置过就跳过。每次做新功能都从最新的上游主线新建分支，换一个能说明用途的分支名。

```sh
git remote add upstream https://github.com/myoozy/tawami-mod.git
git fetch upstream
git switch --no-track -c gamepad-input upstream/main
```

Group related edits into small commits. Before pushing, check for missing or unrelated files. Open a PR from this branch to `myoozy/tawami-mod:main`. Push review fixes to the same branch.

把相关改动分成容易解释的小提交。推送前检查有没有漏交或误加的文件。从这个分支向 `myoozy/tawami-mod:main` 提 PR。按审查意见修改时，继续推送到同一分支即可。

```sh
git status
git diff --stat upstream/main...HEAD
git push -u origin gamepad-input
```

Already mixed several features? Keep your original branch. Start a fresh branch as above, bring over just one feature and ask in the issue if you need help splitting it.

已经把几个功能写在一起了？保留原分支，按上面的方法开新分支，只移入一个功能。不会拆也可以在 Issue 里问。

## Pull Request Rules

1. **One feature per PR.** Keep PRs small, focused, and easy to review. Do not bundle multiple unrelated features into a single PR.
2. **Do not bump versions or release docs.** Do not modify `gradle.properties` version numbers, `CHANGELOG.md`, or unrelated parts of `README.md` in feature PRs unless requested.
3. **Verify code changes.** Use Java 21 and the wrapper (`./gradlew check` or `.\gradlew.bat check` in PowerShell). This includes distribution verification. Describe relevant in-game tests, results and gaps. For docs alone, check links and examples.
4. **Stay within scope.** Avoid unrelated refactors or reformatting files you do not need to touch.

## Sources and assets

For new compatibility rules, model changes or external inputs, add a short
[provenance note](SOURCE_PROVENANCE.md). Name the behavior, actual inputs,
supporting links or tests and any uncertainty. For a pure move, the previous
path or commit in the PR description suffices. No private audit access is
needed. See [model assumptions](docs/MODELS.md) and [dependency notices](THIRD_PARTY_NOTICES.md).

Read [Source provenance](SOURCE_PROVENANCE.md) and [repository instructions](AGENTS.md). Use original implementations, public documentation and black-box observations. Do not consult BeamNG implementation code or retired source-derived adaptations, including through AI tools. Identify external references and licenses for any reused code. Preserve notices. Keep third-party vehicle assets, caches and private data out of commits and issue attachments.

Never copy BeamNG or third-party assets into either repository, even a single
row of a torque curve or a material JSON snippet. Use self-contained synthetic
tests with invented names. Check for original filenames and local paths before
submitting. New real-asset checks belong in the research project, where scripts
read local originals in place without copying or extracting them to disk.

## AI-Assisted Code

Optional planning questions for contributors / 给贡献者的可选问题

- What single problem do I want to solve? / 这次想解决哪一个问题？
- What scope has been agreed, if applicable? / 如果已有讨论，约定的范围是什么？
- How will I know it works? / 怎样验证改动有效？

AI tools are welcome for both writing and reviewing code. You remain responsible for what you submit. Be ready to explain the design, its impact and how you tested it, and to address review feedback. If AI contributed substantially, describe what it did and how you checked the result.

## Review Expectations

Maintainer review time is limited. PRs that bundle too many changes, touch core architecture without prior discussion, or contain unreviewed bulk code may be paused or closed—you are welcome to keep those changes on your own fork or resubmit them as smaller, focused PRs.

---

## 中文指南

新增兼容规则、修改物理模型或引入外部资料时，请在[来源记录](SOURCE_PROVENANCE.md)简述涉及的行为、实际依据、可核对的链接或测试，以及尚不确定的部分。纯搬移只需在 PR 里注明原路径或提交。无需访问私有审计仓库。模型假设写在[模型文档](docs/MODELS.md)，依赖许可写在[第三方声明](THIRD_PARTY_NOTICES.md)。

感谢你对 Tawami 的兴趣！这是早期实验项目，欢迎随时 fork 自己折腾。如果想把改动合入主仓库，请遵守以下几点：

1. **先聊再写：** 中英文任选。先查已有 Issue 和最新主线。小修复、文档改进可以直接提 PR。新功能或核心改动请先开 Issue，说明遇到的问题、最小改动和验证方法，等维护者确认范围。自己的 fork 随时可以试验。
2. **一个 PR 只做一件事：** 保持改动小而清晰，不要把多个无关功能打包成一个大 PR。
3. **版本由维护者管理。** 除非维护者明确要求，功能 PR 请保留 `gradle.properties` 的版本号和发布日志，不要顺手改无关文档或格式。
4. **自己验证。** 代码改动用 Java 21 运行 `./gradlew check`（PowerShell 用 `.\gradlew.bat check`），已包含发布包检查。写明游戏内测试步骤、结果和未测部分。只改文档时检查链接和示例即可。
5. **AI 辅助。** 欢迎用 AI 编写和审查代码。你对提交的改动负责，需要能解释设计、影响和验证结果，并配合解决审查发现的问题。大量使用 AI 时，请说明它做了什么、你如何核验。
6. **说明来源。** 请读[来源记录](SOURCE_PROVENANCE.md)和[仓库说明](AGENTS.md)。可依据公开文档和黑盒观察自行实现。请勿自行或通过 AI 查阅 BeamNG 实现源码或已退役的源码衍生实现。列出外部参考和复用代码的许可证，保留原有声明。不要提交或上传第三方车辆资源、缓存或私人数据。

7. **资产片段也不能复制。** 两个仓库都禁止放入 BeamNG 或第三方资产，哪怕只是一行扭矩数据或一段材质 JSON。测试使用自给自足的合成数据，车辆、零件、节点、材质和网格均用虚构名称。提交前检查原车文件名和本机路径。新增真车测试脚本放在研究项目中，只读访问本机原文件或压缩包，不复制、不解压落盘。

范围过大或未经审查的 PR 可能暂停或关闭。可以保留原分支，按[第一次提交 PR](#first-pr--第一次提交-pr) 的步骤拆分后重提。
