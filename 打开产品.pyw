"""Windows desktop for the eRob module twin, device status and Newton application examples."""
from concurrent.futures import ThreadPoolExecutor
import importlib.util
import json
import os
from pathlib import Path
import sys
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import webbrowser

ROOT = Path(__file__).resolve().parent
os.environ.setdefault("MPLCONFIGDIR", str(ROOT / ".cache" / "matplotlib"))
os.environ.setdefault("NUMBA_CACHE_DIR", str(ROOT / ".cache" / "armnb"))
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _load_workbench_class():
    wb_path = ROOT / "单关节工作台.pyw"
    spec = importlib.util.spec_from_file_location("erob_module_workbench", wb_path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"无法加载单关节工作台模块: {wb_path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module.ModuleTwinWorkbench


class Desktop:
    def __init__(self, root):
        self.root = root
        self.workers = ThreadPoolExecutor(max_workers=2)
        root.title("eRob 关节模组数字孪生 · 产品工作台")
        root.geometry("1460x900")
        root.minsize(1200, 740)
        self.tabs = ttk.Notebook(root)
        self.tabs.pack(fill="both", expand=True, padx=8, pady=6)
        sim = ttk.Frame(self.tabs, padding=0)
        hardware = ttk.Frame(self.tabs, padding=12)
        library = ttk.Frame(self.tabs, padding=12)
        for frame, name in ((sim,"单关节仿真"),(hardware,"实体模组状态"),(library,"产品资料与整臂示例")):
            self.tabs.add(frame, text=f"  {name}  ")
        self.simulation_tab(sim)
        self.hardware_tab(hardware)
        self.library_tab(library)
        self._closed = False
        root.protocol("WM_DELETE_WINDOW", self.close)

    def close(self):
        if self._closed:
            return
        self._closed = True
        wb = getattr(self, "workbench", None)
        if wb is not None and hasattr(wb, "close"):
            try:
                wb.close()
            except Exception:
                pass
        self.workers.shutdown(wait=False, cancel_futures=True)
        try:
            self.root.destroy()
        except Exception:
            pass

    def field(self, frame, text, value, column, row=0, choices=()):
        ttk.Label(frame, text=text).grid(row=row, column=column, sticky="w", padx=5, pady=(5,2))
        v = tk.StringVar(value=value)
        if choices:
            entry = ttk.Combobox(frame, values=choices, textvariable=v, state="readonly", width=20)
        else:
            entry = ttk.Entry(frame, textvariable=v, width=17)
        entry.grid(row=row+1, column=column, sticky="ew", padx=5)
        return v

    def submit(self, work, finished):
        future = self.workers.submit(work)
        def poll():
            if future.done():
                error = future.exception()
                finished(None if error else future.result(), error)
            else:
                self.root.after(100,poll)
        self.root.after(100,poll)

    def simulation_tab(self, parent):
        WorkbenchCls = _load_workbench_class()
        self.workbench = WorkbenchCls(parent, host_window=self.root)

    def hardware_tab(self,parent):
        form=ttk.Frame(parent)
        form.pack(fill="x")
        proto=self.field(form,"通信方式","canopen",0,choices=("canopen","ethercat"))
        node=self.field(form,"节点 / 从站序号","1",1)
        device=self.field(form,"USB-CAN 设备序号","0",2)
        channel=self.field(form,"CAN 通道","0",3)
        interface=self.field(form,"EtherCAT 网卡名","",4)
        actions=ttk.Frame(parent)
        actions.pack(fill="x",pady=12)
        read=ttk.Button(actions,text="读取一次")
        read.pack(side="left")
        monitor=tk.BooleanVar(value=False)
        repeating=ttk.Checkbutton(actions,text="每秒刷新",variable=monitor)
        repeating.pack(side="left",padx=10)
        status=tk.StringVar(value="待连接")
        ttk.Label(actions,textvariable=status).pack(side="left", padx=10)
        log_path=None
        def toggle_log():
            nonlocal log_path
            if log_path is not None:
                log_path=None
                log.configure(text="保存后续读数…")
                return
            chosen=filedialog.asksaveasfilename(parent=self.root,title="选择状态记录文件（已有文件将追加）",confirmoverwrite=False,
                    defaultextension=".jsonl",filetypes=[("逐条 JSON","*.jsonl")])
            if chosen:
                log_path=Path(chosen)
                log.configure(text="结束记录")
        log=ttk.Button(actions,text="保存后续读数…",command=toggle_log)
        log.pack(side="right")
        lookup=ttk.Frame(parent)
        lookup.pack(fill="x",pady=(0,8))
        from communication.fault_lookup import CODE_SOURCES, explain
        first = next(iter(CODE_SOURCES))
        category = self.field(lookup, "报错来源", first, 0, choices=tuple(CODE_SOURCES))
        code = self.field(lookup, "数值", CODE_SOURCES[first][2], 1)
        explanation = tk.StringVar()
        def select_source(*_):
            code.set(CODE_SOURCES[category.get()][2])
            explanation.set("")
        category.trace_add("write", select_source)
        def query():
            group, width, _ = CODE_SOURCES[category.get()]
            try:
                number = int(code.get().strip(), 16 if width else 10)
            except ValueError:
                explanation.set("请按所选进制输入报错码")
                return
            explanation.set(explain(group, number, width))
        ttk.Button(lookup, text="离线查码", command=query).grid(row=1, column=2, padx=8)
        ttk.Label(lookup, textvariable=explanation, wraplength=820).grid(
            row=2, column=0, columnspan=4, padx=5, pady=4, sticky="w")
        box=tk.Text(parent,font=("Consolas",11),wrap="none",state="disabled")
        box.pack(fill="both",expand=True)
        pending=None
        reading=False
        def done(data,error):
            nonlocal pending,reading
            reading=False
            read.state(["!disabled"])
            box.configure(state="normal")
            box.delete("1.0","end")
            if error:
                monitor.set(False)
                status.set("读取失败")
                box.insert("end",str(error))
            else:
                status.set(f"最近读取  {data['timestamp_utc']}  UTC")
                if log_path is not None:
                    try:
                        with log_path.open("a",encoding="utf-8") as stream:
                            stream.write(json.dumps(data,ensure_ascii=False)+"\n")
                    except OSError as err:
                        toggle_log()
                        status.set(f"读数已获取；写入失败：{err}")
                box.insert("end",json.dumps(data,ensure_ascii=False,indent=2))
            box.configure(state="disabled")
            if monitor.get():
                pending=self.root.after(1000,start)
        def start():
            nonlocal pending,reading
            if pending is not None:
                self.root.after_cancel(pending)
                pending=None
            if reading:
                return
            try:
                p,n = proto.get(),int(node.get())
                kwargs = dict(channel=int(channel.get()),device_index=int(device.get()),interface=interface.get() or None)
            except ValueError as error:
                done(None,error)
                return
            def sample():
                from communication.device import read_status
                data=read_status(p,n,**kwargs)
                data["connection"]=({"interface":kwargs["interface"]} if p=="ethercat" else
                                    {"device_index":kwargs["device_index"],"channel":kwargs["channel"]})
                return data
            reading=True
            read.state(["disabled"])
            status.set("读取中…")
            self.submit(sample,done)
        def toggle():
            nonlocal pending
            if monitor.get():
                start()
            elif pending is not None:
                self.root.after_cancel(pending)
                pending=None
        read.configure(command=start)
        repeating.configure(command=toggle)

    def library_tab(self,parent):
        patterns = {"图案一 · 机甲": "pattern_1", "图案二 · 神奈川冲浪里": "pattern_2"}
        tasks = {"回放发布指令": "replay", "从目标重新优化": "optimize"}
        form = ttk.Frame(parent)
        form.pack(fill="x")
        pattern = self.field(form, "示例轨迹", next(iter(patterns)), 0, choices=tuple(patterns))
        action = self.field(form, "运行方式", next(iter(tasks)), 1, choices=tuple(tasks))
        def folder():
            return ROOT / "examples" / patterns[pattern.get()]
        ttk.Button(form, text="查看图案", command=lambda: os.startfile(folder() / "preview.png")).grid(row=1,column=2,padx=6)
        ttk.Button(form, text="查看实机对齐", command=lambda: os.startfile(folder() / "real_alignment.png")).grid(row=1,column=3,padx=6)
        run = ttk.Button(form, text="运行整臂示例")
        run.grid(row=1,column=4,padx=6)
        ttk.Label(parent,text="两幅图案仅演示规划、优化和离线回放。量产模组的多轴 CSP 需按 CANopen 或 EtherCAT 重新设计通信。",wraplength=950).pack(anchor="w",pady=(6,0))
        status = tk.StringVar(value="选择图案后可离线运行完整六轴模型。")
        ttk.Label(parent,textvariable=status,wraplength=950).pack(anchor="w",pady=6)
        def start():
            from examples.run_examples import run as run_example
            selected, mode = folder(), tasks[action.get()]
            run.state(["disabled"])
            status.set(f"{pattern.get()}  ·  {action.get()}，正在计算…")
            def finished(result,error):
                run.state(["!disabled"])
                if error:
                    status.set(f"运行失败：{error}")
                    return
                torque = "通过" if result["torque_limits_passed"] else "超限"
                status.set(f"{selected.name}  ·  平面 RMS {result['planar_rms_mm']:.4f} mm  ·  "
                           f"法向 RMS {result['normal_rms_mm']:.4f} mm  ·  启停扭矩{torque}"
                           f"（峰值占比 {result['torque_limit_fraction']:.1%}）  ·  {selected.name}/output/")
            self.submit(lambda: run_example(selected, mode), finished)
        run.configure(command=start)
        for label,path in (("产品使用说明","README.md"),("参数通用性与标定分级","knowledge/参数通用性与标定分级.md"),("型号与物理结构","mechanics/README.md"),("三维模型官网下载","mechanics/三维模型官网下载.html"),
                 ("模组使用手册（官网下载）","https://www.zeroerr.cn/download/eRob.html"),("控制与状态诊断","knowledge/使用与诊断.md"),
                 ("Newton 整臂轨迹规划示例","examples/README.md"),("完整通信资料","communication/README.md"),
                 ("产品能力与待补项","能力与待补项.md")):
            ttk.Button(parent,text=label,command=lambda p=path:self.open_file(p)).pack(anchor="w",fill="x",pady=4)
        self.docs=tk.Text(parent,wrap="word",padx=10,pady=8,state="disabled")
        self.docs.pack(fill="both",expand=True,pady=8)

    def open_file(self,path):
        try:
            if str(path).startswith(("http://","https://")):
                webbrowser.open(str(path))
                return
            file=ROOT/path
            if file.suffix==".md":
                content=file.read_text(encoding="utf-8-sig")
                self.docs.configure(state="normal")
                self.docs.delete("1.0","end")
                self.docs.insert("end",content)
                self.docs.configure(state="disabled")
            else:
                os.startfile(file)
        except OSError as error:
            messagebox.showerror("资料",str(error))


if __name__=="__main__":
    window=tk.Tk()
    desktop=Desktop(window)
    window.mainloop()
    desktop.close()
