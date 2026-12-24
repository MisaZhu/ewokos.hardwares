# Auto-run the Llama-3.2-1B Q4 benchmark inside the desktop xterm.
export LLM_PB=8
/bin/llm --bench /models/llama.gguf --cubin /models/ops.cubin --ctx 2048 --pp 128 --tg 16
# Keep the xterm window alive after the benchmark finishes.
/bin/shell
