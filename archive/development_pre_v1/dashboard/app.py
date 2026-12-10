"""Dashboard hub. Start through the root run_dashboard.bat launcher."""
import streamlit as st
st.navigation([
    st.Page('bench_dashboard.py',title='Robot setup & tuning',icon='🛠️',default=True),
    st.Page('design_app.py',title='Geometry & CAD',icon='📐'),
]).run()
