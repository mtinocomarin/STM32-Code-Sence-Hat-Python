import argparse
import os
import re
import textwrap
import tkinter as tk
from dataclasses import dataclass, field
from datetime import datetime
from tkinter import filedialog, messagebox, ttk


DEFAULT_PROJECT_PATH = r"C:\Users\mtino\OneDrive\Documents\stm32code\SensorProject"
DEFAULT_OUTPUT_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "generated_flowcharts",
)

KEYWORDS = {
    "if",
    "for",
    "while",
    "switch",
    "return",
    "sizeof",
    "do",
}
FLOW_KEYWORDS = {
    "if",
    "else",
    "for",
    "while",
    "switch",
    "return",
    "continue",
    "break",
}
FUNCTION_RE = re.compile(
    r"^[ \t]*(?P<signature>(?:static\s+)?(?:inline\s+)?(?:const\s+)?"
    r"[A-Za-z_][\w\s\*\(\)]*?\s+(?P<name>[A-Za-z_]\w*)\s*\((?P<params>[^;{}]*)\))\s*\{",
    re.MULTILINE,
)
CALL_RE = re.compile(r"\b([A-Za-z_]\w*)\s*\(")
DEFINE_RE = re.compile(r"^\s*#define\s+([A-Za-z_]\w+)\s+(.+?)\s*$", re.MULTILINE)


@dataclass
class OutlineStep:
    indent: int
    step_type: str
    text: str
    line_no: int
    raw: str


@dataclass
class FunctionInfo:
    name: str
    signature: str
    file_path: str
    start_line: int
    end_line: int
    body: str
    calls: list[str] = field(default_factory=list)
    control_counts: dict[str, int] = field(default_factory=dict)
    outline: list[OutlineStep] = field(default_factory=list)

    @property
    def display_location(self) -> str:
        return f"{os.path.basename(self.file_path)}:{self.start_line}-{self.end_line}"


@dataclass
class AnalysisResult:
    project_root: str
    active_files: list[str]
    functions: dict[str, FunctionInfo]
    key_functions: list[str]
    macros: dict[str, str]
    notes: list[str]
    mermaid: str
    detail_report: str


def normalize_path(path: str) -> str:
    return os.path.normcase(os.path.normpath(path))


def remove_c_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.DOTALL)
    text = re.sub(r"//.*", "", text)
    return text


def count_line(text: str, index: int) -> int:
    return text.count("\n", 0, index) + 1


def find_matching_brace(text: str, brace_index: int) -> int:
    depth = 0
    for index in range(brace_index, len(text)):
        char = text[index]
        if char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return index
    return -1


def read_text_file(path: str) -> str:
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        return handle.read()


def parse_target_sources(cmake_text: str) -> list[str]:
    match = re.search(
        r"target_sources\s*\(\s*\$\{CMAKE_PROJECT_NAME\}\s+PRIVATE(?P<body>.*?)\n\)",
        cmake_text,
        flags=re.DOTALL,
    )
    if not match:
        return []

    results: list[str] = []
    for raw_line in match.group("body").splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line:
            continue
        if line.lower().endswith((".c", ".h", ".cpp")):
            results.append(line.replace("/", os.sep))
    return results


def discover_active_files(project_root: str) -> list[str]:
    cmake_path = os.path.join(project_root, "CMakeLists.txt")
    active_files: list[str] = []

    if os.path.exists(cmake_path):
        cmake_text = read_text_file(cmake_path)
        for relative_path in parse_target_sources(cmake_text):
            absolute_path = os.path.normpath(os.path.join(project_root, relative_path))
            if os.path.exists(absolute_path):
                active_files.append(absolute_path)

    main_c = os.path.join(project_root, "Core", "Src", "main.c")
    if os.path.exists(main_c):
        active_files.insert(0, main_c)

    unique_files: list[str] = []
    seen: set[str] = set()
    for path in active_files:
        normalized = normalize_path(path)
        if normalized not in seen:
            unique_files.append(path)
            seen.add(normalized)

    return unique_files


def extract_calls(body: str, known_functions: set[str], function_name: str) -> list[str]:
    calls: list[str] = []
    seen: set[str] = set()
    for match in CALL_RE.finditer(body):
        name = match.group(1)
        if name in KEYWORDS or name == function_name:
            continue
        if name in seen:
            continue
        if name in known_functions or name.startswith(("HAL_", "MX_", "VL53", "UART", "Pressure", "Safety", "Status")):
            calls.append(name)
            seen.add(name)
    return calls


def control_counts(body: str) -> dict[str, int]:
    return {
        "if": len(re.findall(r"\bif\s*\(", body)),
        "while": len(re.findall(r"\bwhile\s*\(", body)),
        "for": len(re.findall(r"\bfor\s*\(", body)),
        "return": len(re.findall(r"\breturn\b", body)),
    }


def step_text_from_line(line: str) -> tuple[str | None, str | None]:
    stripped = line.strip()
    if not stripped or stripped in {"{", "}"}:
        return None, None

    if stripped.startswith("if(") or stripped.startswith("if "):
        condition = stripped[2:].strip()
        return "condition", f"Check {condition}"
    if stripped.startswith("else if"):
        return "condition", f"Else-if {stripped[4:].strip()}"
    if stripped.startswith("else"):
        return "condition", "Else branch"
    if stripped.startswith("while(") or stripped.startswith("while "):
        condition = stripped[5:].strip()
        if condition == "(1)":
            return "loop", "Runtime loop while(1)"
        return "loop", f"Loop while {condition}"
    if stripped.startswith("for(") or stripped.startswith("for "):
        return "loop", f"Loop {stripped[3:].strip()}"
    if stripped.startswith("switch(") or stripped.startswith("switch "):
        return "condition", f"Switch on {stripped[6:].strip()}"
    if stripped.startswith("return"):
        return "return", stripped.rstrip(";")
    if stripped.startswith("continue"):
        return "action", "Continue loop"
    if stripped.startswith("break"):
        return "action", "Break out of block"

    if stripped.startswith(("uint", "int", "char", "float", "double", "static", "const")) and "{" in stripped and "=" in stripped:
        if "sensor_address" in stripped:
            return "action", "Prepare sensor I2C addresses"
        if "Dev[" in stripped or "Results[" in stripped:
            return "action", "Allocate sensor configuration and result buffers"

    calls = [
        name for name in CALL_RE.findall(stripped)
        if name not in FLOW_KEYWORDS
    ]
    if calls:
        if len(calls) == 1:
            name = calls[0]
            if stripped.startswith("printf"):
                return "action", f"Print status with {name}()"
            return "call", f"Call {name}()"
        joined = ", ".join(f"{name}()" for name in calls[:3])
        if len(calls) > 3:
            joined += ", ..."
        return "call", f"Call {joined}"

    if "=" in stripped and ";" in stripped:
        left = stripped.split("=", 1)[0].strip()
        return "action", f"Update {left}"

    return None, None


def build_outline(function: FunctionInfo) -> list[OutlineStep]:
    outline: list[OutlineStep] = []
    cleaned_body = remove_c_comments(function.body)
    indent_level = 0
    body_lines = cleaned_body.splitlines()

    for index, raw_line in enumerate(body_lines, start=function.start_line + 1):
        line = raw_line.rstrip()
        stripped = line.strip()
        if not stripped:
            continue

        close_braces = len(re.match(r"^\}+", stripped).group(0)) if re.match(r"^\}+", stripped) else 0
        if close_braces:
            indent_level = max(0, indent_level - close_braces)

        step_type, text = step_text_from_line(stripped)
        if text:
            outline.append(
                OutlineStep(
                    indent=indent_level,
                    step_type=step_type or "action",
                    text=text,
                    line_no=index,
                    raw=stripped,
                )
            )

        opens = stripped.count("{")
        closes = stripped.count("}")
        trailing_closes = closes - close_braces
        if opens > 0:
            indent_level += opens
        if trailing_closes > 0:
            indent_level = max(0, indent_level - trailing_closes)

    return dedupe_outline(outline)


def dedupe_outline(outline: list[OutlineStep]) -> list[OutlineStep]:
    compact: list[OutlineStep] = []
    previous_key: tuple[int, str, str] | None = None
    for step in outline:
        current_key = (step.indent, step.step_type, step.text)
        if current_key == previous_key:
            continue
        compact.append(step)
        previous_key = current_key
    return compact


def extract_functions(source_path: str) -> list[FunctionInfo]:
    text = read_text_file(source_path)
    functions: list[FunctionInfo] = []
    preliminary_names: set[str] = set()

    for match in FUNCTION_RE.finditer(text):
        name = match.group("name")
        if name in FLOW_KEYWORDS:
            continue
        preliminary_names.add(name)

    for match in FUNCTION_RE.finditer(text):
        name = match.group("name")
        if name in FLOW_KEYWORDS:
            continue

        brace_index = match.end() - 1
        end_brace = find_matching_brace(text, brace_index)
        if end_brace == -1:
            continue

        start_line = count_line(text, match.start())
        end_line = count_line(text, end_brace)
        body = text[brace_index + 1:end_brace]
        function = FunctionInfo(
            name=name,
            signature=match.group("signature").strip(),
            file_path=source_path,
            start_line=start_line,
            end_line=end_line,
            body=body,
        )
        functions.append(function)

    known_names = {function.name for function in functions} | preliminary_names
    for function in functions:
        function.calls = extract_calls(function.body, known_names, function.name)
        function.control_counts = control_counts(function.body)
        function.outline = build_outline(function)

    return functions


def extract_project_macros(active_files: list[str]) -> dict[str, str]:
    macros: dict[str, str] = {}
    for path in active_files:
        text = read_text_file(path)
        for name, value in DEFINE_RE.findall(text):
            if name in {
                "SENSOR_COUNT",
                "RANGING_FREQUENCY_HZ",
                "RANGING_INTEGRATION_TIME_MS",
                "ZONE_COUNT",
                "HAPTIC_MOTOR_COUNT",
            }:
                macros[name] = value.strip()
    return macros


def choose_key_functions(functions: dict[str, FunctionInfo]) -> list[str]:
    key_functions: list[str] = []
    if "main" in functions:
        key_functions.append("main")

    main_calls = functions["main"].calls if "main" in functions else []
    user_calls = [
        name for name in main_calls
        if name in functions and not name.startswith(("MX_", "HAL_", "SystemClock"))
    ]
    if user_calls:
        key_functions.extend(name for name in user_calls if name not in key_functions)

    preferred = [
        "collect_one_frame",
        "update_haptics_from_results",
        "set_ranging_all",
        "mpu6050_init",
        "PressureSensor_UpdateStreamGate",
        "UART2_SendDma",
        "Safety_SystemFault",
    ]
    for name in preferred:
        if name in functions and name not in key_functions:
            key_functions.append(name)

    if len(key_functions) < 6:
        ranked = sorted(
            functions.values(),
            key=lambda item: (
                item.control_counts.get("if", 0)
                + item.control_counts.get("while", 0) * 2
                + item.control_counts.get("for", 0) * 2,
                len(item.outline),
            ),
            reverse=True,
        )
        for function in ranked:
            if function.name not in key_functions:
                key_functions.append(function.name)
            if len(key_functions) >= 6:
                break

    return key_functions[:6]


def build_project_notes(macros: dict[str, str], functions: dict[str, FunctionInfo]) -> list[str]:
    notes: list[str] = []
    if "main" in functions and "example1" in functions:
        notes.append("`main()` mostly performs STM32 bring-up, then hands control to `example1()` for the sensor application logic.")
    if "RANGING_FREQUENCY_HZ" in macros:
        notes.append(f"VL53L5CX ranging frequency is configured to `{macros['RANGING_FREQUENCY_HZ']}` Hz in the active example.")
    if "RANGING_INTEGRATION_TIME_MS" in macros:
        notes.append(f"Sensor integration time is configured to `{macros['RANGING_INTEGRATION_TIME_MS']}` ms.")
    if "SENSOR_COUNT" in macros:
        notes.append(f"The code initializes `{macros['SENSOR_COUNT']}` VL53L5CX sensors.")
    if "collect_one_frame" in functions:
        notes.append("Frame acquisition waits for every sensor to report data-ready before the runtime loop formats and transmits a combined UART frame.")
    return notes


def relative_paths(project_root: str, paths: list[str]) -> list[str]:
    results: list[str] = []
    for path in paths:
        try:
            results.append(os.path.relpath(path, project_root))
        except ValueError:
            results.append(path)
    return results


def build_detail_report(result: AnalysisResult) -> str:
    lines: list[str] = []
    lines.append(f"Project root: {result.project_root}")
    lines.append("")
    lines.append("Active source files:")
    for path in relative_paths(result.project_root, result.active_files):
        lines.append(f"- {path}")
    lines.append("")
    lines.append("Project notes:")
    for note in result.notes:
        lines.append(f"- {note}")
    lines.append("")

    for name in result.key_functions:
        function = result.functions.get(name)
        if function is None:
            continue
        lines.append(f"{function.name}() [{os.path.relpath(function.file_path, result.project_root)}:{function.start_line}-{function.end_line}]")
        lines.append(f"Signature: {function.signature}")
        lines.append(
            "Complexity markers: "
            f"if={function.control_counts.get('if', 0)}, "
            f"while={function.control_counts.get('while', 0)}, "
            f"for={function.control_counts.get('for', 0)}, "
            f"return={function.control_counts.get('return', 0)}"
        )
        if function.calls:
            lines.append("Calls: " + ", ".join(function.calls))
        lines.append("Flow outline:")
        for step in function.outline:
            indent = "  " * step.indent
            lines.append(f"{indent}- L{step.line_no}: {step.text}")
        lines.append("")

    return "\n".join(lines).strip() + "\n"


def mermaid_node_text(step: OutlineStep) -> str:
    line_prefix = f"L{step.line_no}: "
    return (line_prefix + step.text).replace('"', "'")


def build_mermaid(result: AnalysisResult) -> str:
    lines = ["flowchart TD"]
    function_first_nodes: dict[str, str] = {}
    function_last_nodes: dict[str, str] = {}

    for function_name in result.key_functions:
        function = result.functions.get(function_name)
        if function is None or not function.outline:
            continue

        lines.append(f'    subgraph {function.name}_sg["{function.name}() - {os.path.relpath(function.file_path, result.project_root)}:{function.start_line}-{function.end_line}"]')
        previous_node_id = ""
        last_node_at_indent: dict[int, str] = {}

        for index, step in enumerate(function.outline, start=1):
            node_id = f"{function.name}_{index}"
            if function_name not in function_first_nodes:
                function_first_nodes[function_name] = node_id
            function_last_nodes[function_name] = node_id

            text = mermaid_node_text(step)
            if step.step_type in {"condition", "loop"}:
                lines.append(f'        {node_id}{{"{text}"}}')
            elif step.step_type == "return":
                lines.append(f'        {node_id}(["{text}"])')
            else:
                lines.append(f'        {node_id}["{text}"]')

            if step.indent in last_node_at_indent:
                lines.append(f"        {last_node_at_indent[step.indent]} --> {node_id}")
            elif step.indent > 0 and (step.indent - 1) in last_node_at_indent:
                lines.append(f"        {last_node_at_indent[step.indent - 1]} --> {node_id}")
            elif previous_node_id:
                lines.append(f"        {previous_node_id} --> {node_id}")

            last_node_at_indent[step.indent] = node_id
            for stale_indent in list(last_node_at_indent):
                if stale_indent > step.indent:
                    del last_node_at_indent[stale_indent]
            previous_node_id = node_id

        lines.append("    end")

    if "main" in result.functions:
        for callee in result.functions["main"].calls:
            if callee in function_first_nodes and callee != "main":
                lines.append(f"    {function_first_nodes['main']} -.calls.-> {function_first_nodes[callee]}")

    if "example1" in function_first_nodes and "collect_one_frame" in function_first_nodes:
        lines.append(f"    {function_last_nodes['example1']} -.uses.-> {function_first_nodes['collect_one_frame']}")

    if "example1" in function_first_nodes and "update_haptics_from_results" in function_first_nodes:
        lines.append(f"    {function_last_nodes['example1']} -.updates.-> {function_first_nodes['update_haptics_from_results']}")

    return "\n".join(lines) + "\n"


def analyze_project(project_root: str) -> AnalysisResult:
    active_files = discover_active_files(project_root)
    if not active_files:
        raise FileNotFoundError("Could not find active source files. Check the project path and CMakeLists.txt.")

    functions: dict[str, FunctionInfo] = {}
    for path in active_files:
        if not os.path.exists(path):
            continue
        for function in extract_functions(path):
            functions[function.name] = function

    global_function_names = set(functions)
    for function in functions.values():
        function.calls = extract_calls(function.body, global_function_names, function.name)

    key_functions = choose_key_functions(functions)
    macros = extract_project_macros(active_files)
    placeholder = AnalysisResult(
        project_root=project_root,
        active_files=active_files,
        functions=functions,
        key_functions=key_functions,
        macros=macros,
        notes=[],
        mermaid="",
        detail_report="",
    )
    placeholder.notes = build_project_notes(macros, functions)
    placeholder.mermaid = build_mermaid(placeholder)
    placeholder.detail_report = build_detail_report(placeholder)
    return placeholder


def export_report(result: AnalysisResult, output_dir: str) -> tuple[str, str]:
    os.makedirs(output_dir, exist_ok=True)
    project_name = os.path.basename(os.path.normpath(result.project_root))
    markdown_path = os.path.join(output_dir, f"{project_name}_code_flow.md")
    mermaid_path = os.path.join(output_dir, f"{project_name}_code_flow.mmd")

    markdown_lines = [
        f"# {project_name} Code Flow",
        "",
        f"Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}",
        "",
        "## Project Notes",
        "",
    ]
    markdown_lines.extend(f"- {note}" for note in result.notes)
    markdown_lines.extend(
        [
            "",
            "## Flowchart",
            "",
            "```mermaid",
            result.mermaid.strip(),
            "```",
            "",
            "## Detailed Walkthrough",
            "",
            "```text",
            result.detail_report.strip(),
            "```",
            "",
        ]
    )

    with open(markdown_path, "w", encoding="utf-8") as handle:
        handle.write("\n".join(markdown_lines))
    with open(mermaid_path, "w", encoding="utf-8") as handle:
        handle.write(result.mermaid)

    return markdown_path, mermaid_path


class FlowChartApp(tk.Tk):
    def __init__(self, project_path: str, output_dir: str):
        super().__init__()
        self.title("415 Code Flowchart Analyzer")
        self.geometry("1220x860")
        self.minsize(980, 720)
        self.configure(bg="#f8fafc")

        self.project_path = tk.StringVar(value=project_path)
        self.output_dir = output_dir
        self.status = tk.StringVar(value="Choose a project and generate a flowchart.")
        self.focus_function = tk.StringVar(value="Project Overview")
        self.analysis: AnalysisResult | None = None

        self._canvas_window = None
        self.flow_frame = None
        self.function_names: list[str] = []

        self.build_layout()

    def build_layout(self):
        header = tk.Frame(self, bg="#111827")
        header.pack(fill="x")

        tk.Label(
            header,
            text="415 Code Flowchart Analyzer",
            bg="#111827",
            fg="#ffffff",
            font=("Segoe UI", 18, "bold"),
            padx=18,
            pady=14,
        ).pack(side="left")

        controls = tk.Frame(self, bg="#f8fafc")
        controls.pack(fill="x", padx=18, pady=(16, 8))
        controls.grid_columnconfigure(1, weight=1)

        ttk.Label(controls, text="Project").grid(row=0, column=0, sticky="w")
        ttk.Entry(controls, textvariable=self.project_path).grid(row=0, column=1, sticky="ew", padx=(8, 8))
        ttk.Button(controls, text="Browse", command=self.browse_project).grid(row=0, column=2, sticky="w")
        ttk.Button(controls, text="Generate", command=self.generate).grid(row=0, column=3, sticky="w", padx=(8, 0))
        ttk.Button(controls, text="Save Report", command=self.save_report).grid(row=0, column=4, sticky="w", padx=(8, 0))

        ttk.Label(controls, text="View").grid(row=1, column=0, sticky="w", pady=(10, 0))
        self.focus_combo = ttk.Combobox(
            controls,
            textvariable=self.focus_function,
            state="readonly",
            values=["Project Overview"],
            width=40,
        )
        self.focus_combo.grid(row=1, column=1, sticky="w", padx=(8, 8), pady=(10, 0))
        self.focus_combo.bind("<<ComboboxSelected>>", lambda _event: self.refresh_views())

        ttk.Label(
            controls,
            text="Reads active sources from CMakeLists.txt, then builds a function-by-function flow outline.",
        ).grid(row=1, column=2, columnspan=3, sticky="w", pady=(10, 0))

        notebook = ttk.Notebook(self)
        notebook.pack(fill="both", expand=True, padx=18, pady=(8, 8))

        flow_tab = tk.Frame(notebook, bg="#f8fafc")
        notebook.add(flow_tab, text="Flowchart")

        self.canvas = tk.Canvas(flow_tab, bg="#ffffff", highlightthickness=0)
        y_scroll = ttk.Scrollbar(flow_tab, orient="vertical", command=self.canvas.yview)
        x_scroll = ttk.Scrollbar(flow_tab, orient="horizontal", command=self.canvas.xview)
        self.canvas.configure(yscrollcommand=y_scroll.set, xscrollcommand=x_scroll.set)

        self.canvas.grid(row=0, column=0, sticky="nsew")
        y_scroll.grid(row=0, column=1, sticky="ns")
        x_scroll.grid(row=1, column=0, sticky="ew")
        flow_tab.grid_rowconfigure(0, weight=1)
        flow_tab.grid_columnconfigure(0, weight=1)

        self.flow_frame = tk.Frame(self.canvas, bg="#ffffff")
        self._canvas_window = self.canvas.create_window((0, 0), window=self.flow_frame, anchor="nw")
        self.flow_frame.bind("<Configure>", self.on_flow_configure)
        self.canvas.bind("<Configure>", self.on_canvas_configure)

        detail_tab = tk.Frame(notebook, bg="#f8fafc")
        notebook.add(detail_tab, text="Detailed Report")
        self.detail_text = tk.Text(detail_tab, wrap="word", font=("Consolas", 10))
        self.detail_text.pack(fill="both", expand=True)

        mermaid_tab = tk.Frame(notebook, bg="#f8fafc")
        notebook.add(mermaid_tab, text="Mermaid")
        self.mermaid_text = tk.Text(mermaid_tab, wrap="none", font=("Consolas", 10))
        self.mermaid_text.pack(fill="both", expand=True)

        bottom = tk.Frame(self, bg="#f8fafc")
        bottom.pack(fill="x", padx=18, pady=(0, 18))
        tk.Label(
            bottom,
            textvariable=self.status,
            bg="#f8fafc",
            fg="#111827",
            font=("Segoe UI", 10, "bold"),
            anchor="w",
        ).pack(fill="x")

    def browse_project(self):
        selected = filedialog.askdirectory(title="Choose STM32 project folder", initialdir=self.project_path.get() or DEFAULT_PROJECT_PATH)
        if selected:
            self.project_path.set(selected)

    def on_flow_configure(self, _event=None):
        self.canvas.configure(scrollregion=self.canvas.bbox("all"))

    def on_canvas_configure(self, event):
        if self._canvas_window is not None:
            self.canvas.itemconfigure(self._canvas_window, width=event.width)

    def generate(self):
        project_root = self.project_path.get().strip()
        if not project_root:
            messagebox.showerror("Missing path", "Choose a project folder first.")
            return

        try:
            self.analysis = analyze_project(project_root)
        except Exception as exc:
            messagebox.showerror("Analysis failed", str(exc))
            self.status.set("Analysis failed")
            return

        self.function_names = ["Project Overview"] + self.analysis.key_functions
        self.focus_combo.configure(values=self.function_names)
        self.focus_function.set("Project Overview")
        self.refresh_views()
        self.status.set(
            f"Analyzed {len(self.analysis.active_files)} active file(s) and "
            f"{len(self.analysis.functions)} function(s) from {os.path.basename(project_root)}."
        )

    def save_report(self):
        if self.analysis is None:
            messagebox.showwarning("No analysis", "Generate a flowchart first.")
            return

        try:
            markdown_path, mermaid_path = export_report(self.analysis, self.output_dir)
        except Exception as exc:
            messagebox.showerror("Save failed", str(exc))
            return

        self.status.set(f"Saved report to {markdown_path}")
        messagebox.showinfo("Saved", f"Markdown: {markdown_path}\nMermaid: {mermaid_path}")

    def refresh_views(self):
        if self.analysis is None:
            return

        self.render_flowchart()
        self.detail_text.delete("1.0", tk.END)
        self.detail_text.insert("1.0", self.analysis.detail_report)
        self.mermaid_text.delete("1.0", tk.END)
        self.mermaid_text.insert("1.0", self.analysis.mermaid)

    def functions_for_current_view(self) -> list[FunctionInfo]:
        if self.analysis is None:
            return []

        selected = self.focus_function.get()
        if selected == "Project Overview":
            return [self.analysis.functions[name] for name in self.analysis.key_functions if name in self.analysis.functions]

        function = self.analysis.functions.get(selected)
        return [function] if function is not None else []

    def render_flowchart(self):
        for child in self.flow_frame.winfo_children():
            child.destroy()

        if self.analysis is None:
            return

        header = tk.Label(
            self.flow_frame,
            text=f"Project: {self.analysis.project_root}",
            bg="#ffffff",
            fg="#111827",
            font=("Segoe UI", 13, "bold"),
            anchor="w",
            justify="left",
        )
        header.pack(fill="x", padx=20, pady=(20, 8))

        notes_text = "\n".join(f"- {note}" for note in self.analysis.notes)
        notes = tk.Label(
            self.flow_frame,
            text=notes_text,
            bg="#ffffff",
            fg="#475569",
            font=("Segoe UI", 10),
            anchor="w",
            justify="left",
        )
        notes.pack(fill="x", padx=20, pady=(0, 18))

        for function in self.functions_for_current_view():
            section = tk.Frame(self.flow_frame, bg="#ffffff", highlightbackground="#d1d5db", highlightthickness=1)
            section.pack(fill="x", padx=20, pady=(0, 20))

            title = tk.Label(
                section,
                text=f"{function.name}()  [{os.path.relpath(function.file_path, self.analysis.project_root)}:{function.start_line}-{function.end_line}]",
                bg="#ffffff",
                fg="#111827",
                font=("Segoe UI", 12, "bold"),
                anchor="w",
            )
            title.pack(fill="x", padx=16, pady=(12, 6))

            info = tk.Label(
                section,
                text=(
                    f"{function.signature}\n"
                    f"Calls: {', '.join(function.calls) if function.calls else 'none detected'}"
                ),
                bg="#ffffff",
                fg="#475569",
                font=("Consolas", 9),
                anchor="w",
                justify="left",
            )
            info.pack(fill="x", padx=16, pady=(0, 12))

            chart = tk.Canvas(section, bg="#f8fafc", height=max(320, 110 + len(function.outline) * 88), highlightthickness=0)
            chart.pack(fill="both", expand=True, padx=8, pady=(0, 8))
            self.draw_function_chart(chart, function)

    def draw_function_chart(self, canvas: tk.Canvas, function: FunctionInfo):
        previous_point: tuple[int, int] | None = None
        y = 40
        box_width = 220
        box_height = 54
        indent_width = 150
        type_colors = {
            "call": "#dcfce7",
            "condition": "#fef3c7",
            "loop": "#dbeafe",
            "return": "#fee2e2",
            "action": "#e2e8f0",
        }

        for step in function.outline:
            x = 70 + step.indent * indent_width
            fill = type_colors.get(step.step_type, "#e2e8f0")
            outline = "#64748b"

            if step.step_type in {"condition", "loop"}:
                half_w = box_width // 2
                half_h = box_height // 2
                points = [
                    x + half_w, y,
                    x + box_width, y + half_h,
                    x + half_w, y + box_height,
                    x, y + half_h,
                ]
                canvas.create_polygon(points, fill=fill, outline=outline, width=2)
            else:
                canvas.create_rectangle(x, y, x + box_width, y + box_height, fill=fill, outline=outline, width=2)

            canvas.create_text(
                x + box_width / 2,
                y + box_height / 2,
                text=textwrap.fill(f"L{step.line_no}: {step.text}", width=28),
                width=box_width - 18,
                fill="#0f172a",
                font=("Segoe UI", 9, "bold" if step.step_type in {"condition", "loop"} else "normal"),
                justify="center",
            )

            center = (int(x + box_width / 2), int(y + box_height / 2))
            if previous_point is not None:
                canvas.create_line(
                    previous_point[0],
                    previous_point[1] + box_height // 2,
                    previous_point[0],
                    center[1],
                    center[0],
                    center[1] - box_height // 2,
                    arrow="last",
                    width=2,
                    fill="#475569",
                    smooth=False,
                )
            previous_point = center
            y += 86

        canvas.configure(scrollregion=canvas.bbox("all"))


def run_cli_generation(project_path: str, output_dir: str) -> tuple[str, str]:
    analysis = analyze_project(project_path)
    return export_report(analysis, output_dir)


def main():
    parser = argparse.ArgumentParser(description="Analyze STM32 C code and generate a detailed flowchart report.")
    parser.add_argument("--project", default=DEFAULT_PROJECT_PATH, help="Path to the project to analyze.")
    parser.add_argument("--output-dir", default=DEFAULT_OUTPUT_DIR, help="Folder for exported markdown and Mermaid files.")
    parser.add_argument("--generate-only", action="store_true", help="Generate the report files without opening the GUI.")
    parser.add_argument("--port", default="", help="Accepted for app-switcher compatibility; not used by this tool.")
    parser.add_argument("--baud", type=int, default=250000, help="Accepted for app-switcher compatibility; not used by this tool.")
    parser.add_argument("--demo", action="store_true", help="Accepted for app-switcher compatibility; not used by this tool.")
    args = parser.parse_args()

    if args.generate_only:
        markdown_path, mermaid_path = run_cli_generation(args.project, args.output_dir)
        print(f"Saved markdown report to: {markdown_path}")
        print(f"Saved Mermaid flowchart to: {mermaid_path}")
        return

    app = FlowChartApp(args.project, args.output_dir)
    app.mainloop()


if __name__ == "__main__":
    main()
