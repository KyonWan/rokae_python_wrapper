import argparse

import gradio as gr
import numpy as np

from rokae_python_wrapper.rokae_zmq_client import RokaeZmqClient, RokaeZmqClientError

#  python -m rokae_python_wrapper.grippers.linkerhand_debug_ui --address ipc:///tmp/rokae_server_5555

DEFAULT_OPEN = [170, 120, 230, 230, 230, 230, 128, 128, 128, 60]
DEFAULT_CLOSE = [120, 120, 90, 90, 90, 230, 128, 128, 128, 60]

JOINT_LABELS = [
    "关节1 手指1弯曲",
    "关节2 手指1侧摆",
    "关节3 手指2弯曲",
    "关节4 手指3弯曲",
    "关节5 手指4弯曲",
    "关节6 手指5弯曲",
    "关节7 手指2侧摆",
    "关节8 手指4侧摆",
    "关节9 手指5侧摆",
    "关节10 手指1旋转",
]


def build_ui(address: str):
    client = RokaeZmqClient(address)
    # 5 组内存预设，用来对比多组关节角度效果（本次运行内有效）
    presets = [
        [int((o + c) / 2) for o, c in zip(DEFAULT_OPEN, DEFAULT_CLOSE)]
        for _ in range(5)
    ]

    with gr.Blocks(
        title="Linkerhand 关节角调试",
        css="""
        #apply-button-vertical {
            height: 200vh;      /* 尽量铺满竖向 */
            width: 100px;        /* 变窄一点 */
            padding: 0.25rem;   /* 减少内边距 */
            font-size: 0.9rem;  /* 字体略小一点，整体更修长 */
        }
        """
    ) as demo:
        with gr.Row():
            # 左侧主控制区域
            with gr.Column(scale=4):
                gr.Markdown(
                    "## Linkerhand 灵巧手关节调试\n"
                    "- 通过滑条或直接输入数值修改 10 个关节角度（0-255）。\n"
                    "- **不会实时下发**，只有点击“下发当前角度”时才发送到灵巧手。\n"
                )

                address_box = gr.Textbox(
                    value=address,
                    label="ZMQ 地址",
                    interactive=True,
                )
                reconnect_btn = gr.Button("重新连接")
                status_box = gr.Textbox(label="状态", interactive=False)

                sliders = []
                with gr.Row():
                    preset_open_btn = gr.Button("填入张开预设")
                    preset_close_btn = gr.Button("填入闭合预设")

                with gr.Column():
                    for i in range(10):
                        sliders.append(
                            gr.Slider(
                                minimum=0,
                                maximum=255,
                                step=1,
                                value=int((DEFAULT_OPEN[i] + DEFAULT_CLOSE[i]) / 2),
                                label=JOINT_LABELS[i],
                            )
                        )

                with gr.Column():
                    gr.Markdown("### 预设关节角度（仅当前会话内生效）")
                    preset_texts = []
                    preset_rows = []
                    for i in range(5):
                        with gr.Row():
                            preset_apply = gr.Button(f"应用预设 {i + 1}")
                            preset_save = gr.Button(f"保存当前到预设 {i + 1}")
                        preset_text = gr.Textbox(
                            value="",
                            label=f"预设 {i + 1} 当前角度",
                            interactive=False,
                        )
                        preset_rows.append((preset_apply, preset_save))
                        preset_texts.append(preset_text)

            # 右侧一整列长按钮，用于统一下发当前角度（竖着的一长条）
            with gr.Column(scale=1):
                apply_btn = gr.Button(
                    "下发当前角度",
                    variant="primary",
                    elem_id="apply-button-vertical",
                )

        def do_reconnect(addr: str):
            nonlocal client
            try:
                client.close()
            except Exception:
                pass
            client = RokaeZmqClient(addr)
            return f"已连接到 {addr}"

        def fill_open():
            return [int(v) for v in DEFAULT_OPEN]

        def fill_close():
            return [int(v) for v in DEFAULT_CLOSE]

        def apply_angles(*values):
            angles = [int(v) for v in values]
            try:
                client.set_hand_angles(angles)
            except RokaeZmqClientError as e:
                return f"下发失败: {e}"
            except Exception as e:
                return f"下发失败: {e}"
            return f"已下发角度: {angles}"

        def _format_preset(idx: int) -> str:
            return f"预设 {idx + 1}: {presets[idx]}"

        def save_preset(idx: int, *values):
            nonlocal presets
            presets[idx] = [int(v) for v in values]
            return _format_preset(idx)

        def apply_preset(idx: int):
            return [int(v) for v in presets[idx]]

        reconnect_btn.click(do_reconnect, inputs=address_box, outputs=status_box)
        preset_open_btn.click(fill_open, inputs=None, outputs=sliders)
        preset_close_btn.click(fill_close, inputs=None, outputs=sliders)
        apply_btn.click(apply_angles, inputs=sliders, outputs=status_box)

        # 初始化预设显示
        for i in range(5):
            preset_texts[i].value = _format_preset(i)

        for i, (preset_apply_btn, preset_save_btn) in enumerate(preset_rows):
            preset_apply_btn.click(
                fn=lambda idx=i: apply_preset(idx),
                inputs=None,
                outputs=sliders,
            )
            preset_save_btn.click(
                fn=lambda *vals, idx=i: save_preset(idx, *vals),
                inputs=sliders,
                outputs=preset_texts[i],
            )

    return demo


def main():
    parser = argparse.ArgumentParser(description="Linkerhand 关节调试界面")
    parser.add_argument(
        "--address",
        type=str,
        default="tcp://127.0.0.1:5555",
        help="Rokae ZMQ 服务器地址，例如 tcp://127.0.0.1:5555",
    )
    parser.add_argument(
        "--share",
        action="store_true",
        help="是否开启 Gradio 外网分享（默认只在本机访问）",
    )
    args = parser.parse_args()

    demo = build_ui(args.address)
    demo.launch(share=args.share)


if __name__ == "__main__":
    main()

