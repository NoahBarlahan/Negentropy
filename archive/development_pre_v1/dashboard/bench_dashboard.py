"""Bench settings and measured telemetry. No closed-loop actuator control."""
import copy,io,json
from pathlib import Path
import numpy as np
import pandas as pd
import streamlit as st
from robot_store import load,save,revision,header,record_run,DATA,NAMES
from bench_link import capture,stationary_summary

st.set_page_config(page_title='Negentropy · Robot bench',page_icon='🤖',layout='wide')
st.title('Robot setup & tuning notebook')
st.caption('Start with servo zero and IMU checks. Settings persist on disk; no walking or PID controller is running.')
if 'bench_cfg' not in st.session_state:
    st.session_state.bench_cfg=load();st.session_state.bench_revision=revision(st.session_state.bench_cfg)
c=st.session_state.bench_cfg
st.info('Measured thigh axis spacing: 2.611 in (66.3194 mm). Measured knee height above floor: 1.629 in (41.3766 mm). Knee height is a pose reference, not confirmed shin length.')
setup,imu,history=st.tabs(['Dimensions, zero & tuning','BMI270 / recorded plots','Saved history'])
with setup:
    with st.form('bench_settings'):
        updated=copy.deepcopy(c)
        st.subheader('Geometry · millimeters')
        cols=st.columns(3)
        for i,(key,label) in enumerate((('height_mm','Overall target height'),('thigh_length_mm','Hip axis → knee axis'),('knee_axis_height_mm','Knee axis height above floor'),('shin_length_mm','Knee axis → foot reference (confirm from CAD)'),('foot_radius_mm','Foot radius (assumption until measured)'))):
            with cols[i%3]: updated['geometry'][key]=st.number_input(label,min_value=.1,max_value=1000.,value=c['geometry'][key],step=.1,key='bench_'+key)
        updated['geometry_notes']=st.text_area('Measurement notes',c['geometry_notes'])
        st.subheader('Servo reference pulses')
        st.caption('Zero is a pulse in microseconds for your mechanical reference, not library angle 0°. Use zero_servos.bat for hardware testing. These fields only save settings.')
        for name in NAMES:
            with st.expander(name.replace('_',' ').title()):
                s=updated['servos'][name];original=c['servos'][name]
                for key,label in (('zero_us','Mechanical-zero pulse (us)'),('min_us','Minimum permitted pulse (us)'),('max_us','Maximum permitted pulse (us)')):
                    s[key]=st.number_input(label,min_value=1000,max_value=2000,value=int(original[key]),key=name+key)
                s['direction']=st.selectbox('Positive joint-angle direction',[-1,1],index=0 if original['direction']==-1 else 1,key=name+'direction')
                s['us_per_degree']=st.number_input('Measured microseconds per degree (blank until calibrated)',min_value=.1,max_value=100.,value=original['us_per_degree'],key=name+'scale')
                s['calibrated']=st.checkbox('Mechanical zero, direction and travel tested',value=original['calibrated'],key=name+'calibrated')
        st.subheader('Candidate PID settings · stored only')
        st.caption('No gains are sent to the ESP32. Units planned: error in degrees, output correction in microseconds, time in seconds. KP: us/deg; KI: us/(deg·s); KD: us·s/deg. Start at zero; actual control design is pending.')
        for axis in ('pitch','roll'):
            with st.expander(axis.title()+' candidate controller'):
                for key in ('kp','ki','kd','setpoint_deg','output_limit_us'):
                    low,high=(-45.,45.) if key=='setpoint_deg' else (0.,300.) if key=='output_limit_us' else (0.,10000.)
                    updated['pid'][axis][key]=st.number_input(axis+' '+key,min_value=low,max_value=high,value=float(c['pid'][axis][key]),key=axis+key)
        with st.expander('Future gait targets · stored only'):
            for key,lo,hi in (('step_mm',0.,100.),('lift_mm',0.,100.),('period_s',1.,30.)):
                updated['gait'][key]=st.number_input(key,min_value=lo,max_value=hi,value=float(c['gait'][key]))
        updated['hardware']['esp32_board']=st.text_input('Exact ESP32 board',c['hardware']['esp32_board'])
        updated['hardware']['imu_orientation']=st.text_input('IMU mounting / axes',c['hardware']['imu_orientation'])
        updated['hardware']['pins_confirmed']=st.checkbox('Firmware pin assignments checked against my board',value=c['hardware']['pins_confirmed'])
        updated['notes']=st.text_area('Trial notes / what changed',c['notes'])
        submitted=st.form_submit_button('Save settings & history',type='primary')
    if submitted:
        try:
            rec=save(updated,updated['notes'],expected=st.session_state.bench_revision)
            st.session_state.bench_cfg=updated;st.session_state.bench_revision=rec['revision'];c=updated
            st.success('Saved revision '+rec['revision']+'. No hardware commands sent.')
        except (ValueError,OSError) as exc: st.error(str(exc))
    st.download_button('Download robot_config.h reference',header(c),'robot_config.h','text/plain')
    st.download_button('Download robot settings JSON',json.dumps(c,indent=2),'robot_settings.json','application/json')
    st.caption('The header is a future-firmware reference; WALKING_ENABLED is false and unconfirmed shin length is NAN. Export/reflash is explicit, not live synchronization. Width/mass/pose design lives on the Geometry & CAD page.')
with imu:
    st.write('Upload firmware/bench_tools/bench_tools.ino, confirm its pin configuration, then connect USB. Only one program can own the COM port. IMU capture sends IMU_START, which disables servo PWM.')
    port=st.text_input('ESP32 serial port',placeholder='COM5')
    if st.button('Capture 5 seconds of real BMI270 data',disabled=not port):
        try:
            with st.spinner('Capturing real sensor readings…'):
                rows,text,messages=capture(port,5)
                summary=stationary_summary(rows)
                run=record_run(text,c,summary)
                st.success('Saved trial '+run);st.json(summary)
                st.session_state.bench_run=run
        except Exception as exc: st.error(str(exc))
    files=sorted((DATA/'runs').glob('*.csv'),reverse=True)
    selected=st.selectbox('Recorded trial',files,format_func=lambda p:p.stem,index=0 if files else None)
    upload=st.file_uploader('Or inspect telemetry CSV',type=['csv'])
    frame=None
    try:
        if upload: frame=pd.read_csv(upload)
        elif selected:
            frame=pd.read_csv(selected)
            meta=selected.with_suffix('.json')
            if meta.exists():
                with st.expander('Saved settings at capture (PID not applied by bench firmware)'): st.json(json.loads(meta.read_text()))
        if frame is not None:
            if len(frame)>200000: raise ValueError('Use a CSV with at most 200,000 rows.')
            numeric=frame.apply(pd.to_numeric,errors='coerce')
            if 't_ms' not in numeric or numeric['t_ms'].isna().any(): raise ValueError('CSV needs finite t_ms timestamps.')
            numeric=numeric.replace([np.inf,-np.inf],np.nan)
            numeric['time_s']=(numeric['t_ms']-numeric['t_ms'].iloc[0])/1000
            for title,fields in (('Acceleration (g)',['ax_g','ay_g','az_g']),('Angular rate (deg/s)',['gx_dps','gy_dps','gz_dps']),('Tilt / target (degrees)',['pitch_deg','roll_deg','setpoint_deg']),('Controller terms · only when recorded',['error_deg','p_term','i_term','d_term','output_us'])):
                available=[key for key in fields if key in numeric]
                if available:
                    st.write(title);st.line_chart(numeric.set_index('time_s')[available])
            st.dataframe(frame.tail(50),hide_index=True)
    except Exception as exc: st.error('Cannot read telemetry: '+str(exc))
    st.caption('BMI270 tilt here is accelerometer-only, unreliable during acceleration. No yaw heading estimate. PID plots appear only if future telemetry includes those measured controller columns. No simulated PID performance is shown.')
    st.code('t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,pitch_deg,roll_deg,setpoint_deg,error_deg,p_term,i_term,d_term,output_us')
with history:
    st.write('History is a record of settings and measured trials, not an automatic learning/autotuning system.')
    records=sorted((DATA/'settings_history').glob('*.json'),reverse=True)
    chosen=st.selectbox('Settings revision',records,format_func=lambda p:p.stem,index=0 if records else None)
    if chosen:
        record=json.loads(chosen.read_text());st.json(record)
        st.download_button('Download this saved revision',json.dumps(record['settings'],indent=2),'saved_robot_settings.json','application/json')
    st.caption('Files: data/robot_settings.json, data/settings_history/, data/runs/. Back up data/ to retain your measurements and tuning history.')
