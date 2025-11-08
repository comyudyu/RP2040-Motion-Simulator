#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Motion Simulator GUI Controller
RP2040 모션 시뮬레이터 제어 프로그램

Requirements:
    pip install pyserial matplotlib
"""

import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext
import serial
import serial.tools.list_ports
import threading
import time
import queue
from datetime import datetime

class MotionSimulatorGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("🔊 Motion Simulator Controller v2.1")
        self.root.geometry("1200x800")
        self.root.resizable(True, True)
        
        # 시리얼 포트 변수
        self.serial_port = None
        self.serial_thread = None
        self.running = False
        self.data_queue = queue.Queue()
        
        # 설정 변수
        self.config = {
            'CPR': tk.StringVar(value='7200'),
            'MOTOR_T': tk.StringVar(value='40'),
            'ENC_T': tk.StringVar(value='20'),
            'ANGLE_MIN': tk.StringVar(value='-10.0'),
            'ANGLE_MAX': tk.StringVar(value='10.0'),
            'KP': tk.StringVar(value='1.0'),
            'KI': tk.StringVar(value='0.0'),
            'KD': tk.StringVar(value='0.0'),
            'AUDIO_GAIN': tk.StringVar(value='40'),
            'AUDIO_EN': tk.BooleanVar(value=True),
            'ENC1_DIR': tk.StringVar(value='1'),
            'ENC2_DIR': tk.StringVar(value='1'),
        }
        
        # 상태 변수
        self.target_angle1 = tk.DoubleVar(value=0.0)
        self.target_angle2 = tk.DoubleVar(value=0.0)
        self.current_angle1 = tk.DoubleVar(value=0.0)
        self.current_angle2 = tk.DoubleVar(value=0.0)
        self.pwm1 = tk.IntVar(value=0)
        self.pwm2 = tk.IntVar(value=0)
        
        # 계산된 값
        self.gear_ratio = tk.StringVar(value='0.00')
        self.motor_cpr = tk.StringVar(value='0.0')
        
        # GUI 생성
        self.create_gui()
        
        # 주기적 업데이트
        self.update_status()
        
    def create_gui(self):
        # 스타일 설정
        style = ttk.Style()
        style.theme_use('clam')
        
        # 메인 프레임
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        main_frame.columnconfigure(1, weight=1)
        main_frame.rowconfigure(1, weight=1)
        
        # 상단: 연결 패널
        self.create_connection_panel(main_frame)
        
        # 왼쪽: 설정 패널
        self.create_settings_panel(main_frame)
        
        # 중앙: 모니터링 패널
        self.create_monitoring_panel(main_frame)
        
        # 오른쪽: 제어 패널
        self.create_control_panel(main_frame)
        
        # 하단: 로그 패널
        self.create_log_panel(main_frame)
        
        # 초기 포트 스캔 (로그 패널 생성 후)
        self.refresh_ports()
    
    def create_connection_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="연결 설정", padding="10")
        frame.grid(row=0, column=0, columnspan=3, sticky=(tk.W, tk.E), pady=(0, 10))
        
        # 포트 선택
        ttk.Label(frame, text="포트:").grid(row=0, column=0, padx=5)
        self.port_combo = ttk.Combobox(frame, width=20, state='readonly')
        self.port_combo.grid(row=0, column=1, padx=5)
        
        ttk.Button(frame, text="🔍 새로고침", command=self.refresh_ports).grid(row=0, column=2, padx=5)
        
        # 연결 버튼
        self.connect_btn = ttk.Button(frame, text="🔌 연결", command=self.toggle_connection)
        self.connect_btn.grid(row=0, column=3, padx=5)
        
        # 상태 표시
        self.status_label = ttk.Label(frame, text="● 연결 안됨", foreground="red")
        self.status_label.grid(row=0, column=4, padx=20)
    
    def create_settings_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="설정", padding="10")
        frame.grid(row=1, column=0, sticky=(tk.W, tk.E, tk.N, tk.S), padx=(0, 5))
        
        # 엔코더 설정
        ttk.Label(frame, text="엔코더 설정", font=('', 10, 'bold')).grid(row=0, column=0, columnspan=2, pady=(0, 5))
        
        self.create_setting_row(frame, 1, "CPR:", 'CPR', "엔코더 분해능")
        self.create_setting_row(frame, 2, "모터 톱니:", 'MOTOR_T', "모터 풀리 톱니 수")
        self.create_setting_row(frame, 3, "엔코더 톱니:", 'ENC_T', "엔코더 풀리 톱니 수")
        
        # 계산된 값
        ttk.Separator(frame, orient='horizontal').grid(row=4, column=0, columnspan=2, sticky=(tk.W, tk.E), pady=10)
        
        ttk.Label(frame, text="기어비:").grid(row=5, column=0, sticky=tk.W, pady=2)
        ttk.Label(frame, textvariable=self.gear_ratio, foreground="blue").grid(row=5, column=1, sticky=tk.W)
        
        ttk.Label(frame, text="모터 CPR:").grid(row=6, column=0, sticky=tk.W, pady=2)
        ttk.Label(frame, textvariable=self.motor_cpr, foreground="blue").grid(row=6, column=1, sticky=tk.W)
        
        # 각도 범위
        ttk.Separator(frame, orient='horizontal').grid(row=7, column=0, columnspan=2, sticky=(tk.W, tk.E), pady=10)
        ttk.Label(frame, text="각도 범위", font=('', 10, 'bold')).grid(row=8, column=0, columnspan=2, pady=(0, 5))
        
        self.create_setting_row(frame, 9, "최소 각도:", 'ANGLE_MIN', "최소 각도 (도)")
        self.create_setting_row(frame, 10, "최대 각도:", 'ANGLE_MAX', "최대 각도 (도)")
        
        # PID 설정
        ttk.Separator(frame, orient='horizontal').grid(row=11, column=0, columnspan=2, sticky=(tk.W, tk.E), pady=10)
        ttk.Label(frame, text="PID 게인", font=('', 10, 'bold')).grid(row=12, column=0, columnspan=2, pady=(0, 5))
        
        self.create_setting_row(frame, 13, "Kp:", 'KP', "비례 게인")
        self.create_setting_row(frame, 14, "Ki:", 'KI', "적분 게인")
        self.create_setting_row(frame, 15, "Kd:", 'KD', "미분 게인")
        
        # 오디오 설정
        ttk.Separator(frame, orient='horizontal').grid(row=16, column=0, columnspan=2, sticky=(tk.W, tk.E), pady=10)
        ttk.Label(frame, text="오디오 설정", font=('', 10, 'bold')).grid(row=17, column=0, columnspan=2, pady=(0, 5))
        
        self.create_setting_row(frame, 18, "게인:", 'AUDIO_GAIN', "오디오 게인 (0-100)")
        
        ttk.Label(frame, text="활성화:").grid(row=19, column=0, sticky=tk.W, pady=2)
        ttk.Checkbutton(frame, variable=self.config['AUDIO_EN'], 
                       command=lambda: self.send_setting('AUDIO_EN', '1' if self.config['AUDIO_EN'].get() else '0')).grid(row=19, column=1, sticky=tk.W)
        
        # 엔코더 방향
        ttk.Separator(frame, orient='horizontal').grid(row=20, column=0, columnspan=2, sticky=(tk.W, tk.E), pady=10)
        ttk.Label(frame, text="엔코더 방향", font=('', 10, 'bold')).grid(row=21, column=0, columnspan=2, pady=(0, 5))
        
        ttk.Label(frame, text="모터 1:").grid(row=22, column=0, sticky=tk.W, pady=2)
        dir1_frame = ttk.Frame(frame)
        dir1_frame.grid(row=22, column=1, sticky=tk.W)
        ttk.Radiobutton(dir1_frame, text="정방향", variable=self.config['ENC1_DIR'], value='1',
                       command=lambda: self.send_setting('ENC1_DIR', '1')).pack(side=tk.LEFT)
        ttk.Radiobutton(dir1_frame, text="역방향", variable=self.config['ENC1_DIR'], value='-1',
                       command=lambda: self.send_setting('ENC1_DIR', '-1')).pack(side=tk.LEFT)
        
        ttk.Label(frame, text="모터 2:").grid(row=23, column=0, sticky=tk.W, pady=2)
        dir2_frame = ttk.Frame(frame)
        dir2_frame.grid(row=23, column=1, sticky=tk.W)
        ttk.Radiobutton(dir2_frame, text="정방향", variable=self.config['ENC2_DIR'], value='1',
                       command=lambda: self.send_setting('ENC2_DIR', '1')).pack(side=tk.LEFT)
        ttk.Radiobutton(dir2_frame, text="역방향", variable=self.config['ENC2_DIR'], value='-1',
                       command=lambda: self.send_setting('ENC2_DIR', '-1')).pack(side=tk.LEFT)
        
        # 버튼
        ttk.Separator(frame, orient='horizontal').grid(row=24, column=0, columnspan=2, sticky=(tk.W, tk.E), pady=10)
        
        btn_frame = ttk.Frame(frame)
        btn_frame.grid(row=25, column=0, columnspan=2, pady=5)
        
        ttk.Button(btn_frame, text="📥 불러오기", command=self.load_config).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_frame, text="💾 저장", command=self.save_config).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_frame, text="🔄 기본값", command=self.default_config).pack(side=tk.LEFT, padx=2)
        ttk.Button(btn_frame, text="📤 전송", command=self.send_all_settings).pack(side=tk.LEFT, padx=2)
    
    def create_setting_row(self, parent, row, label_text, var_key, tooltip=""):
        ttk.Label(parent, text=label_text).grid(row=row, column=0, sticky=tk.W, pady=2)
        entry = ttk.Entry(parent, textvariable=self.config[var_key], width=15)
        entry.grid(row=row, column=1, sticky=(tk.W, tk.E), pady=2)
        entry.bind('<Return>', lambda e: self.send_setting(var_key, self.config[var_key].get()))
    
    def create_monitoring_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="실시간 모니터링", padding="10")
        frame.grid(row=1, column=1, sticky=(tk.W, tk.E, tk.N, tk.S), padx=5)
        
        # 모터 1
        motor1_frame = ttk.LabelFrame(frame, text="모터 1 (왼쪽 채널)", padding="10")
        motor1_frame.pack(fill=tk.BOTH, expand=True, pady=5)
        
        ttk.Label(motor1_frame, text="목표 각도:", font=('', 9)).pack(anchor=tk.W)
        ttk.Label(motor1_frame, textvariable=self.target_angle1, font=('', 16, 'bold'), 
                 foreground='green').pack(anchor=tk.W)
        
        ttk.Label(motor1_frame, text="현재 각도:", font=('', 9)).pack(anchor=tk.W, pady=(10, 0))
        ttk.Label(motor1_frame, textvariable=self.current_angle1, font=('', 16, 'bold'), 
                 foreground='blue').pack(anchor=tk.W)
        
        ttk.Label(motor1_frame, text="PWM 출력:", font=('', 9)).pack(anchor=tk.W, pady=(10, 0))
        
        pwm1_frame = ttk.Frame(motor1_frame)
        pwm1_frame.pack(fill=tk.X, pady=5)
        
        self.pwm1_progress = ttk.Progressbar(pwm1_frame, mode='determinate', 
                                            maximum=250, variable=self.pwm1)
        self.pwm1_progress.pack(fill=tk.X)
        
        self.pwm1_label = ttk.Label(motor1_frame, textvariable=self.pwm1, font=('', 12, 'bold'))
        self.pwm1_label.pack()
        
        # 모터 2
        motor2_frame = ttk.LabelFrame(frame, text="모터 2 (오른쪽 채널)", padding="10")
        motor2_frame.pack(fill=tk.BOTH, expand=True, pady=5)
        
        ttk.Label(motor2_frame, text="목표 각도:", font=('', 9)).pack(anchor=tk.W)
        ttk.Label(motor2_frame, textvariable=self.target_angle2, font=('', 16, 'bold'), 
                 foreground='green').pack(anchor=tk.W)
        
        ttk.Label(motor2_frame, text="현재 각도:", font=('', 9)).pack(anchor=tk.W, pady=(10, 0))
        ttk.Label(motor2_frame, textvariable=self.current_angle2, font=('', 16, 'bold'), 
                 foreground='blue').pack(anchor=tk.W)
        
        ttk.Label(motor2_frame, text="PWM 출력:", font=('', 9)).pack(anchor=tk.W, pady=(10, 0))
        
        pwm2_frame = ttk.Frame(motor2_frame)
        pwm2_frame.pack(fill=tk.X, pady=5)
        
        self.pwm2_progress = ttk.Progressbar(pwm2_frame, mode='determinate', 
                                            maximum=250, variable=self.pwm2)
        self.pwm2_progress.pack(fill=tk.X)
        
        self.pwm2_label = ttk.Label(motor2_frame, textvariable=self.pwm2, font=('', 12, 'bold'))
        self.pwm2_label.pack()
        
        # 정보
        info_frame = ttk.Frame(frame)
        info_frame.pack(fill=tk.BOTH, pady=10)
        
        ttk.Label(info_frame, text="💡 팁: 모터가 스테레오 스피커로 작동합니다!", 
                 foreground='blue', wraplength=250).pack()
    
    def create_control_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="제어", padding="10")
        frame.grid(row=1, column=2, sticky=(tk.W, tk.E, tk.N, tk.S), padx=(5, 0))
        
        # 캘리브레이션
        cal_frame = ttk.LabelFrame(frame, text="캘리브레이션", padding="10")
        cal_frame.pack(fill=tk.X, pady=5)
        
        ttk.Button(cal_frame, text="🎯 중심 위치 설정", 
                  command=self.calibrate_center, width=20).pack(pady=2)
        ttk.Label(cal_frame, text="현재 위치를 중심(0도)으로", 
                 font=('', 8)).pack()
        
        ttk.Button(cal_frame, text="🔄 리셋", 
                  command=self.reset_position, width=20).pack(pady=(10, 2))
        ttk.Label(cal_frame, text="중심 위치로 이동", 
                 font=('', 8)).pack()
        
        # 모터 테스트
        test_frame = ttk.LabelFrame(frame, text="모터 테스트", padding="10")
        test_frame.pack(fill=tk.X, pady=5)
        
        ttk.Label(test_frame, text="모터 1:", font=('', 9, 'bold')).pack(anchor=tk.W)
        m1_frame = ttk.Frame(test_frame)
        m1_frame.pack(fill=tk.X, pady=2)
        ttk.Button(m1_frame, text="◀ 역방향", 
                  command=lambda: self.test_motor('M1-')).pack(side=tk.LEFT, padx=2)
        ttk.Button(m1_frame, text="정방향 ▶", 
                  command=lambda: self.test_motor('M1+')).pack(side=tk.LEFT, padx=2)
        
        ttk.Label(test_frame, text="모터 2:", font=('', 9, 'bold')).pack(anchor=tk.W, pady=(10, 0))
        m2_frame = ttk.Frame(test_frame)
        m2_frame.pack(fill=tk.X, pady=2)
        ttk.Button(m2_frame, text="◀ 역방향", 
                  command=lambda: self.test_motor('M2-')).pack(side=tk.LEFT, padx=2)
        ttk.Button(m2_frame, text="정방향 ▶", 
                  command=lambda: self.test_motor('M2+')).pack(side=tk.LEFT, padx=2)
        
        # 정보 읽기
        info_frame = ttk.LabelFrame(frame, text="정보", padding="10")
        info_frame.pack(fill=tk.X, pady=5)
        
        ttk.Button(info_frame, text="📊 정보 읽기", 
                  command=self.get_info, width=20).pack(pady=2)
        ttk.Button(info_frame, text="📈 상태 읽기", 
                  command=self.get_status, width=20).pack(pady=2)
        
        # SimTools 테스트
        simtools_frame = ttk.LabelFrame(frame, text="SimTools 테스트", padding="10")
        simtools_frame.pack(fill=tk.X, pady=5)
        
        ttk.Label(simtools_frame, text="값 입력 (0-1024):", font=('', 9)).pack(anchor=tk.W)
        
        test_val_frame = ttk.Frame(simtools_frame)
        test_val_frame.pack(fill=tk.X, pady=2)
        
        self.simtools_val = tk.StringVar(value='512')
        ttk.Entry(test_val_frame, textvariable=self.simtools_val, width=10).pack(side=tk.LEFT, padx=2)
        ttk.Button(test_val_frame, text="전송", 
                  command=self.send_simtools_test).pack(side=tk.LEFT, padx=2)
        
        # 오디오 테스트
        audio_frame = ttk.LabelFrame(frame, text="오디오 테스트", padding="10")
        audio_frame.pack(fill=tk.X, pady=5)
        
        ttk.Label(audio_frame, text="주파수 (Hz):", font=('', 9)).pack(anchor=tk.W)
        
        # 왼쪽 채널
        left_frame = ttk.Frame(audio_frame)
        left_frame.pack(fill=tk.X, pady=2)
        ttk.Label(left_frame, text="왼쪽:", width=6).pack(side=tk.LEFT)
        self.audio_left_freq = tk.StringVar(value='440')
        ttk.Entry(left_frame, textvariable=self.audio_left_freq, width=8).pack(side=tk.LEFT, padx=2)
        
        # 오른쪽 채널
        right_frame = ttk.Frame(audio_frame)
        right_frame.pack(fill=tk.X, pady=2)
        ttk.Label(right_frame, text="오른쪽:", width=6).pack(side=tk.LEFT)
        self.audio_right_freq = tk.StringVar(value='880')
        ttk.Entry(right_frame, textvariable=self.audio_right_freq, width=8).pack(side=tk.LEFT, padx=2)
        
        # 오디오 전송 버튼
        audio_btn_frame = ttk.Frame(audio_frame)
        audio_btn_frame.pack(fill=tk.X, pady=5)
        ttk.Button(audio_btn_frame, text="🔊 재생", 
                  command=self.send_audio_test).pack(side=tk.LEFT, padx=2)
        ttk.Button(audio_btn_frame, text="🔇 정지", 
                  command=self.stop_audio_test).pack(side=tk.LEFT, padx=2)
        
        ttk.Label(audio_frame, text="💡 모터가 스피커로 작동합니다!", 
                 font=('', 8), foreground='blue', wraplength=200).pack(pady=5)
    
    def create_log_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="로그", padding="10")
        frame.grid(row=2, column=0, columnspan=3, sticky=(tk.W, tk.E, tk.N, tk.S), pady=(10, 0))
        
        self.log_text = scrolledtext.ScrolledText(frame, height=10, width=80, 
                                                  font=('Consolas', 9))
        self.log_text.pack(fill=tk.BOTH, expand=True)
        
        # 로그 제어
        log_control = ttk.Frame(frame)
        log_control.pack(fill=tk.X, pady=(5, 0))
        
        ttk.Button(log_control, text="🗑️ 로그 지우기", 
                  command=lambda: self.log_text.delete(1.0, tk.END)).pack(side=tk.LEFT)
    
    def log(self, message, level='INFO'):
        # log_text가 아직 생성되지 않았으면 콘솔에만 출력
        if not hasattr(self, 'log_text'):
            print(f"[LOG] {message}")
            return
            
        timestamp = datetime.now().strftime('%H:%M:%S.%f')[:-3]
        colors = {'INFO': 'black', 'ERROR': 'red', 'SUCCESS': 'green', 'WARNING': 'orange'}
        
        self.log_text.insert(tk.END, f"[{timestamp}] ", 'timestamp')
        self.log_text.insert(tk.END, f"{message}\n", level.lower())
        
        self.log_text.tag_config('timestamp', foreground='gray')
        self.log_text.tag_config('info', foreground=colors['INFO'])
        self.log_text.tag_config('error', foreground=colors['ERROR'])
        self.log_text.tag_config('success', foreground=colors['SUCCESS'])
        self.log_text.tag_config('warning', foreground=colors['WARNING'])
        
        self.log_text.see(tk.END)
    
    def refresh_ports(self):
        try:
            ports = [port.device for port in serial.tools.list_ports.comports()]
            self.port_combo['values'] = ports
            if ports:
                self.port_combo.current(0)
                self.log(f"포트 스캔 완료: {len(ports)}개 발견")
            else:
                self.log("포트를 찾을 수 없습니다", 'WARNING')
        except Exception as e:
            self.log(f"포트 스캔 오류: {e}", 'ERROR')
    
    def toggle_connection(self):
        if self.running:
            self.disconnect()
        else:
            self.connect()
    
    def connect(self):
        port = self.port_combo.get()
        if not port:
            messagebox.showerror("오류", "포트를 선택해주세요")
            return
        
        try:
            self.serial_port = serial.Serial(port, 115200, timeout=0.1)
            self.running = True
            
            self.serial_thread = threading.Thread(target=self.read_serial, daemon=True)
            self.serial_thread.start()
            
            self.status_label.config(text="● 연결됨", foreground="green")
            self.connect_btn.config(text="🔌 연결 해제")
            self.port_combo.config(state='disabled')
            
            self.log(f"✅ {port}에 연결됨", 'SUCCESS')
            
            # 초기 정보 읽기
            time.sleep(1)
            self.get_info()
            
        except Exception as e:
            messagebox.showerror("연결 오류", f"포트 연결 실패:\n{e}")
            self.log(f"❌ 연결 실패: {e}", 'ERROR')
    
    def disconnect(self):
        self.running = False
        
        if self.serial_thread:
            self.serial_thread.join(timeout=1)
        
        if self.serial_port and self.serial_port.is_open:
            self.serial_port.close()
        
        self.status_label.config(text="● 연결 안됨", foreground="red")
        self.connect_btn.config(text="🔌 연결")
        self.port_combo.config(state='readonly')
        
        self.log("연결 해제됨", 'WARNING')
    
    def read_serial(self):
        while self.running:
            try:
                if self.serial_port.in_waiting:
                    line = self.serial_port.readline().decode('utf-8', errors='ignore').strip()
                    if line:
                        self.data_queue.put(line)
            except Exception as e:
                self.log(f"읽기 오류: {e}", 'ERROR')
                break
            time.sleep(0.01)
    
    def send_command(self, cmd):
        if not self.serial_port or not self.serial_port.is_open:
            self.log("포트가 연결되지 않았습니다", 'ERROR')
            return False
        
        try:
            self.serial_port.write(f"{cmd}\n".encode())
            self.log(f"→ {cmd}")
            return True
        except Exception as e:
            self.log(f"전송 오류: {e}", 'ERROR')
            return False
    
    def send_setting(self, key, value):
        self.send_command(f"SET:{key}:{value}")
    
    def send_all_settings(self):
        for key, var in self.config.items():
            if key == 'AUDIO_EN':
                value = '1' if var.get() else '0'
            else:
                value = var.get()
            self.send_setting(key, value)
            time.sleep(0.05)
        self.log("✅ 모든 설정 전송 완료", 'SUCCESS')
    
    def get_info(self):
        self.send_command("GET:INFO")
    
    def get_status(self):
        self.send_command("GET:STATUS")
    
    def calibrate_center(self):
        if messagebox.askyesno("캘리브레이션", "현재 위치를 중심(0도)으로 설정하시겠습니까?"):
            self.send_command("CAL:CENTER")
    
    def reset_position(self):
        self.send_command("RESET")
    
    def save_config(self):
        self.send_command("SAVE")
    
    def load_config(self):
        self.send_command("LOAD")
    
    def default_config(self):
        if messagebox.askyesno("기본값 복원", "설정을 기본값으로 되돌리시겠습니까?"):
            self.send_command("DEFAULT")
    
    def test_motor(self, motor):
        self.send_command(f"TEST:{motor}")
    
    def send_simtools_test(self):
        try:
            val = int(self.simtools_val.get())
            val = max(0, min(1024, val))
            cmd = f"A{val}B{val}"
            self.send_command(cmd)
        except ValueError:
            messagebox.showerror("오류", "올바른 숫자를 입력해주세요 (0-1024)")
    
    def send_audio_test(self):
        try:
            left_freq = int(self.audio_left_freq.get())
            right_freq = int(self.audio_right_freq.get())
            
            left_freq = max(0, min(2000, left_freq))
            right_freq = max(0, min(2000, right_freq))
            
            cmd = f"AUDIO:L:{left_freq},R:{right_freq}"
            self.send_command(cmd)
        except ValueError:
            messagebox.showerror("오류", "올바른 주파수를 입력해주세요 (0-2000)")
    
    def stop_audio_test(self):
        self.send_command("AUDIO:L:0,R:0")
    
    def update_status(self):
        # 큐에서 데이터 처리
        while not self.data_queue.empty():
            try:
                line = self.data_queue.get_nowait()
                self.process_response(line)
            except queue.Empty:
                break
        
        # 주기적 호출
        self.root.after(50, self.update_status)
    
    def process_response(self, line):
        self.log(f"← {line}")
        
        if line.startswith("STATUS:"):
            # STATUS:target1,target2,current1,current2,pwm1,pwm2
            try:
                parts = line.split(':')[1].split(',')
                self.target_angle1.set(float(parts[0]))
                self.target_angle2.set(float(parts[1]))
                self.current_angle1.set(float(parts[2]))
                self.current_angle2.set(float(parts[3]))
                self.pwm1.set(abs(int(parts[4])))
                self.pwm2.set(abs(int(parts[5])))
            except:
                pass
        
        elif line.startswith("CPR:"):
            self.config['CPR'].set(line.split(':')[1])
        elif line.startswith("MOTOR_T:"):
            self.config['MOTOR_T'].set(line.split(':')[1])
        elif line.startswith("ENC_T:"):
            self.config['ENC_T'].set(line.split(':')[1])
        elif line.startswith("ANGLE_MIN:"):
            self.config['ANGLE_MIN'].set(line.split(':')[1])
        elif line.startswith("ANGLE_MAX:"):
            self.config['ANGLE_MAX'].set(line.split(':')[1])
        elif line.startswith("KP:"):
            self.config['KP'].set(line.split(':')[1])
        elif line.startswith("KI:"):
            self.config['KI'].set(line.split(':')[1])
        elif line.startswith("KD:"):
            self.config['KD'].set(line.split(':')[1])
        elif line.startswith("AUDIO_GAIN:"):
            self.config['AUDIO_GAIN'].set(line.split(':')[1])
        elif line.startswith("AUDIO_EN:"):
            self.config['AUDIO_EN'].set(line.split(':')[1] == '1')
        elif line.startswith("ENC1_DIR:"):
            self.config['ENC1_DIR'].set(line.split(':')[1])
        elif line.startswith("ENC2_DIR:"):
            self.config['ENC2_DIR'].set(line.split(':')[1])
        elif line.startswith("GEAR_RATIO:"):
            self.gear_ratio.set(line.split(':')[1])
        elif line.startswith("MOTOR_CPR:"):
            self.motor_cpr.set(line.split(':')[1])

if __name__ == "__main__":
    root = tk.Tk()
    app = MotionSimulatorGUI(root)
    root.mainloop()
