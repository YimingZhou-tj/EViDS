"""Scenario-only GUI integration; manual planning and simulator settings stay separate."""
import datetime
import json
import shutil
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox
import numpy as np
from scipy.io import savemat
from . import maneuver_library as library


class ScenarioGuiMixin:
    def create_scrollable_control_panel(self, parent, width):
        """Keep the existing Save button reachable when scene controls need more height."""
        shell=ttk.Frame(parent,width=width)
        existing=parent.pack_slaves()
        shell.pack(side=tk.RIGHT,fill=tk.Y,padx=10,pady=10,**({'before':existing[0]} if existing else {}))
        shell.pack_propagate(False)
        canvas=tk.Canvas(shell,highlightthickness=0,background='#eef2f6',width=width-18)
        bar=ttk.Scrollbar(shell,orient=tk.VERTICAL,command=canvas.yview)
        bar.pack(side=tk.RIGHT,fill=tk.Y)
        canvas.pack(side=tk.LEFT,fill=tk.BOTH,expand=True)
        canvas.configure(yscrollcommand=bar.set)
        content=ttk.Frame(canvas)
        window=canvas.create_window((0,0),window=content,anchor='nw')
        content.bind('<Configure>',lambda event:canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>',lambda event:canvas.itemconfigure(window,width=event.width))
        canvas.bind('<MouseWheel>',lambda event:canvas.yview_scroll(-int(event.delta/120),'units'))
        self.control_panel_canvas=canvas
        return content

    def init_scenario_panel(self, parent):
        self.scenario_catalog = library.load_catalog(self.scenario_database)
        self.scenario_bundle = None
        self.scenario_export_array = None
        self.scenario_map_name = None
        self.scenario_choices = []
        frame = ttk.LabelFrame(parent, text='Scenario: scene / maneuver')
        frame.pack(fill=tk.X, pady=5)
        self.scene_combo = ttk.Combobox(frame, state='readonly')
        self.scene_combo.pack(fill=tk.X, padx=2, pady=2)
        self.scene_combo.set('1. Load a map, then select a scene')
        self.scene_combo.bind('<<ComboboxSelected>>', self.on_scene_selected)
        self.scenario_combo = ttk.Combobox(frame, state='readonly')
        self.scenario_combo.pack(fill=tk.X, padx=2, pady=2)
        self.scenario_combo.set('2. Select a supported maneuver')
        self.scenario_combo.bind('<<ComboboxSelected>>', self.on_maneuver_selected)
        buttons = ttk.Frame(frame)
        buttons.pack(fill=tk.X)
        self.gen_scenario_btn = ttk.Button(buttons, text='Generate Full Path', state=tk.DISABLED,
                                          command=self.generate_scenario_trajectory)
        self.gen_scenario_btn.pack(side=tk.LEFT, expand=True, fill=tk.X)
        ttk.Button(buttons, text='Details', command=self.show_scenario_details).pack(side=tk.RIGHT)

    def is_scenario_export(self):
        return (getattr(self, 'scenario_bundle', None) is not None and self.export_data is not None
                and self.export_data is self.scenario_export_array)

    def invalidate_scenario_export(self):
        # Do not erase a manually planned trajectory when browsing the scenario menus.
        if self.is_scenario_export():
            self.export_data = None
            self.planned_trajectory = None
            self.start_point = None
            self.end_point = None
            self.waypoints = []
            self.save_btn.config(state=tk.DISABLED)
            self.plan_btn.config(state=tk.DISABLED)
            if self.map_mgr.is_loaded():self.refresh_plot()
        self.scenario_bundle = None
        self.scenario_export_array = None

    def refresh_scenario_scenes(self, map_name):
        self.invalidate_scenario_export()
        self.scenario_map_name = map_name.replace('\\','/').split('/')[-1]
        self.scene_ids = list(self.scenario_catalog['scenes'])
        self.scene_combo['values'] = [self.scenario_catalog['scenes'][k]['label_en'] for k in self.scene_ids]
        # Keep all scene categories visible, including those with no evidenced site on a map.
        preferred = next((i for i,k in enumerate(self.scene_ids)
                          if library.choices(self.scenario_catalog,self.scenario_map_name,k)),0)
        self.scene_combo.current(preferred)
        self.on_scene_selected()

    def on_scene_selected(self, event=None):
        self.invalidate_scenario_export()
        index = self.scene_combo.current()
        self.scenario_choices = []
        if index >= 0 and self.scenario_map_name:
            scene = self.scene_ids[index]
            self.scenario_choices = library.choices(self.scenario_catalog,self.scenario_map_name,scene)
        self.scenario_combo['values'] = [p.get('menu_label',p['label']) for p in self.scenario_choices]
        if self.scenario_choices:
            self.scenario_combo.current(0)
            self.gen_scenario_btn.config(state=tk.NORMAL)
            self.on_maneuver_selected()
        else:
            self.scenario_combo.set('No supported placement on this map')
            self.gen_scenario_btn.config(state=tk.DISABLED)
            self.status_label.config(text='No screened scene/maneuver placement on this map. Details shows restrictions.')

    def selected_placement(self):
        index = self.scenario_combo.current()
        return self.scenario_choices[index] if 0 <= index < len(self.scenario_choices) else None

    def on_maneuver_selected(self, event=None):
        self.invalidate_scenario_export()
        p = self.selected_placement()
        if p:
            warning = ' TRAFFIC ISOLATION REQUIRED.' if p['screening'].get('traffic_isolation_required') else ''
            self.status_label.config(text=p['label']+' | '+p['screening']['status']+warning+' Details: parameters / limits.')

    def generate_library_scenario(self):
        if not self.carla_mgr.is_connected() or not self.map_mgr.is_loaded():
            messagebox.showwarning('Warning','Please connect to CARLA and load a map first.')
            return
        placement = self.selected_placement()
        if placement is None:return
        self.invalidate_scenario_export()
        try:
            carla_map = self.carla_mgr.get_map()
            if carla_map.name.replace('\\','/').split('/')[-1] != placement['map']:
                raise ValueError('Selected placement does not belong to the currently loaded map.')
            library.check_map(self.scenario_catalog,carla_map)
            bundle = library.make_bundle(self.scenario_database,self.scenario_catalog,placement)
            trajectory = np.asarray(bundle['world_xyz'],dtype=float)
            seed = np.asarray(bundle['pose_seed_carla_xyz'],dtype=float)
            self.scenario_bundle = bundle
            self.scenario_export_array = seed
            self.export_data = seed
            self.planned_trajectory = trajectory
            self.start_point = trajectory[0,:2].tolist()
            self.end_point = trajectory[-1,:2].tolist()
            self.waypoints = []
            self.refresh_plot()
            self.save_btn.config(state=tk.NORMAL)
            self.plan_btn.config(state=tk.DISABLED)
            self.status_label.config(text='Reference: {} points; CarSim import: 2 points. Speed remains in CarSim. {}'.format(
                len(trajectory),'Traffic isolation required.' if placement['screening'].get('traffic_isolation_required') else 'Geometry only.'))
        except Exception as exc:
            self.scenario_bundle = None
            self.scenario_export_array = None
            self.export_data = None
            self.planned_trajectory = None
            self.save_btn.config(state=tk.DISABLED)
            self.status_label.config(text='Scenario generation failed')
            messagebox.showerror('Scenario library error',str(exc))

    def save_library_scenario(self, legacy_script_dir):
        try:
            stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
            folder = library.ROOT/'exports'/(stamp+'_'+self.scenario_bundle['placement']['id'])
            self.last_scenario_export = library.export_bundle(self.scenario_bundle,folder,savemat=savemat)
            # Retain the original receiving interface and path; never put the full path here.
            legacy_dir=Path(legacy_script_dir)/'traj';legacy_dir.mkdir(parents=True,exist_ok=True)
            fixed=legacy_dir/'connect2simulink.mat'
            if fixed.exists():shutil.copy2(str(fixed),str(folder/'previous_connect2simulink.mat'))
            savemat(str(legacy_dir/('trajectory_'+stamp+'.mat')),{'trajectory_data':self.export_data})
            temporary=legacy_dir/('connect2simulink_'+stamp+'.tmp.mat')
            savemat(str(temporary),{'trajectory_data':self.export_data})
            temporary.replace(fixed)
            self.status_label.config(text='Full path exported to '+str(folder))
            self.show_carsim_path_dialog()
        except Exception as exc:
            messagebox.showerror('Scenario export error',str(exc))

    def show_scenario_details(self):
        p = self.selected_placement()
        scene_index = self.scene_combo.current()
        scene = self.scene_ids[scene_index] if scene_index >= 0 and hasattr(self,'scene_ids') else None
        candidates = library.choices(self.scenario_catalog,self.scenario_map_name or '',scene)
        supported = {item['maneuver_id'] for item in candidates}
        unavailable = [d['label_en'] for k,d in self.scenario_catalog['definitions'].items()
                       if d['kind']!='existing' and k not in supported]
        detail = dict(map=self.scenario_map_name,scene=self.scenario_catalog['scenes'].get(scene),
            selected=p,definition=self.scenario_catalog['definitions'][p['maneuver_id']] if p else None,
            unavailable_here=unavailable,not_available_explanation='No passing placement in the current catalog; not proof that the whole map is impossible.',
            screening_rejections=[r for r in self.scenario_catalog['unsupported'] if r['map']==self.scenario_map_name and r['scene_id']==scene],
            limits=self.scenario_catalog['limitations'],coordinate_contract=library.FRAME_NOTE)
        dialog=tk.Toplevel(self.root);dialog.title('Scenario parameters and support');dialog.geometry('850x620')
        text=tk.Text(dialog,wrap=tk.WORD,font=('Consolas',10))
        scroll=ttk.Scrollbar(dialog,command=text.yview);scroll.pack(side=tk.RIGHT,fill=tk.Y)
        text.configure(yscrollcommand=scroll.set);text.pack(fill=tk.BOTH,expand=True)
        text.insert('1.0',json.dumps(detail,ensure_ascii=False,indent=2));text.configure(state=tk.DISABLED)
