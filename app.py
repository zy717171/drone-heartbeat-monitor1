import streamlit as st
import pandas as pd
import numpy as np
import json
import time
import math
from datetime import datetime, timedelta
from streamlit_folium import folium_static
import folium
from folium.plugins import Draw
from shapely.geometry import Point, Polygon, LineString
from shapely.ops import nearest_points
import random

st.set_page_config(page_title="无人机地面站系统", layout="wide")

def setup_autorefresh():
    if 'last_refresh' not in st.session_state:
        st.session_state.last_refresh = time.time()
    
    if st.session_state.get('page') == 'flight_monitor':
        current_time = time.time()
        if current_time - st.session_state.last_refresh >= 1:
            st.session_state.last_refresh = current_time
            st.experimental_rerun()

setup_autorefresh()

def init_session_state():
    if 'page' not in st.session_state:
        st.session_state.page = 'flight_plan'
    if 'coord_system' not in st.session_state:
        st.session_state.coord_system = 'GCJ-02'
    if 'heartbeat_data' not in st.session_state:
        st.session_state.heartbeat_data = []
    if 'heartbeat_seq' not in st.session_state:
        st.session_state.heartbeat_seq = 0
    if 'last_heartbeat_time' not in st.session_state:
        st.session_state.last_heartbeat_time = time.time()
    if 'connection_status' not in st.session_state:
        st.session_state.connection_status = '正常'
    if 'show_timeout_alert' not in st.session_state:
        st.session_state.show_timeout_alert = False
    if 'waypoint_a' not in st.session_state:
        st.session_state.waypoint_a = {'lat': 30.5728, 'lon': 114.2879}
    if 'waypoint_b' not in st.session_state:
        st.session_state.waypoint_b = {'lat': 30.5748, 'lon': 114.2909}
    if 'waypoint_a_set' not in st.session_state:
        st.session_state.waypoint_a_set = False
    if 'waypoint_b_set' not in st.session_state:
        st.session_state.waypoint_b_set = False
    if 'flight_height' not in st.session_state:
        st.session_state.flight_height = 50
    if 'safety_radius' not in st.session_state:
        st.session_state.safety_radius = 5
    if 'obstacles' not in st.session_state:
        st.session_state.obstacles = []
    if 'routes' not in st.session_state:
        st.session_state.routes = {}
    if 'selected_route' not in st.session_state:
        st.session_state.selected_route = None
    if 'flight_status' not in st.session_state:
        st.session_state.flight_status = 'idle'
    if 'current_waypoint' not in st.session_state:
        st.session_state.current_waypoint = 0
    if 'flight_start_time' not in st.session_state:
        st.session_state.flight_start_time = None
    if 'battery' not in st.session_state:
        st.session_state.battery = 100
    if 'current_position' not in st.session_state:
        st.session_state.current_position = None
    if 'gcs_status' not in st.session_state:
        st.session_state.gcs_status = {'status': 'online', 'latency': 25, 'packet_loss': 0}
    if 'obc_status' not in st.session_state:
        st.session_state.obc_status = {'status': 'online', 'latency': 15, 'packet_loss': 0}
    if 'fcu_status' not in st.session_state:
        st.session_state.fcu_status = {'status': 'online', 'latency': 10, 'packet_loss': 0}

class CoordConverter:
    PI = math.pi
    AXIS = 6378245.0
    OFFSET = 0.00669342162296594323
    
    @staticmethod
    def wgs84_to_gcj02(lon, lat):
        if CoordConverter.out_of_china(lon, lat):
            return lon, lat
        d_lat = CoordConverter._transform_lat(lon - 105.0, lat - 35.0)
        d_lon = CoordConverter._transform_lon(lon - 105.0, lat - 35.0)
        rad_lat = lat / 180.0 * CoordConverter.PI
        magic = math.sin(rad_lat)
        magic = 1 - CoordConverter.OFFSET * magic * magic
        sqrt_magic = math.sqrt(magic)
        d_lat = (d_lat * 180.0) / ((CoordConverter.AXIS * (1 - CoordConverter.OFFSET)) / (magic * sqrt_magic) * CoordConverter.PI)
        d_lon = (d_lon * 180.0) / (CoordConverter.AXIS / sqrt_magic * math.cos(rad_lat) * CoordConverter.PI)
        mg_lat = lat + d_lat
        mg_lon = lon + d_lon
        return mg_lon, mg_lat
    
    @staticmethod
    def gcj02_to_wgs84(lon, lat):
        if CoordConverter.out_of_china(lon, lat):
            return lon, lat
        d_lat = CoordConverter._transform_lat(lon - 105.0, lat - 35.0)
        d_lon = CoordConverter._transform_lon(lon - 105.0, lat - 35.0)
        rad_lat = lat / 180.0 * CoordConverter.PI
        magic = math.sin(rad_lat)
        magic = 1 - CoordConverter.OFFSET * magic * magic
        sqrt_magic = math.sqrt(magic)
        d_lat = (d_lat * 180.0) / ((CoordConverter.AXIS * (1 - CoordConverter.OFFSET)) / (magic * sqrt_magic) * CoordConverter.PI)
        d_lon = (d_lon * 180.0) / (CoordConverter.AXIS / sqrt_magic * math.cos(rad_lat) * CoordConverter.PI)
        mg_lat = lat + d_lat
        mg_lon = lon + d_lon
        return lon * 2 - mg_lon, lat * 2 - mg_lat
    
    @staticmethod
    def _transform_lat(x, y):
        ret = -100.0 + 2.0 * x + 3.0 * y + 0.2 * y * y + 0.1 * x * y + 0.2 * math.sqrt(abs(x))
        ret += (20.0 * math.sin(6.0 * x * CoordConverter.PI) + 20.0 * math.sin(2.0 * x * CoordConverter.PI)) * 2.0 / 3.0
        ret += (20.0 * math.sin(y * CoordConverter.PI) + 40.0 * math.sin(y / 3.0 * CoordConverter.PI)) * 2.0 / 3.0
        ret += (160.0 * math.sin(y / 12.0 * CoordConverter.PI) + 320 * math.sin(y * CoordConverter.PI / 30.0)) * 2.0 / 3.0
        return ret
    
    @staticmethod
    def _transform_lon(x, y):
        ret = 300.0 + x + 2.0 * y + 0.1 * x * x + 0.1 * x * y + 0.1 * math.sqrt(abs(x))
        ret += (20.0 * math.sin(6.0 * x * CoordConverter.PI) + 20.0 * math.sin(2.0 * x * CoordConverter.PI)) * 2.0 / 3.0
        ret += (20.0 * math.sin(x * CoordConverter.PI) + 40.0 * math.sin(x / 3.0 * CoordConverter.PI)) * 2.0 / 3.0
        ret += (150.0 * math.sin(x / 12.0 * CoordConverter.PI) + 300.0 * math.sin(x / 30.0 * CoordConverter.PI)) * 2.0 / 3.0
        return ret
    
    @staticmethod
    def out_of_china(lon, lat):
        if lon < 72.004 or lon > 137.8347:
            return True
        if lat < 0.8293 or lat > 55.8271:
            return True
        return False

def generate_heartbeat():
    now = time.time()
    st.session_state.heartbeat_seq += 1
    st.session_state.last_heartbeat_time = now
    st.session_state.connection_status = '正常'
    st.session_state.show_timeout_alert = False
    
    heartbeat = {
        'seq': st.session_state.heartbeat_seq,
        'timestamp': datetime.fromtimestamp(now).strftime('%H:%M:%S.%f')[:-3],
        'status': '正常'
    }
    st.session_state.heartbeat_data.insert(0, heartbeat)
    if len(st.session_state.heartbeat_data) > 10:
        st.session_state.heartbeat_data.pop()

def check_connection_timeout():
    if time.time() - st.session_state.last_heartbeat_time > 3:
        st.session_state.connection_status = '超时'
        st.session_state.show_timeout_alert = True

def haversine(lat1, lon1, lat2, lon2):
    R = 6371000
    d_lat = math.radians(lat2 - lat1)
    d_lon = math.radians(lon2 - lon1)
    a = math.sin(d_lat/2)**2 + math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(d_lon/2)**2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
    return R * c

def generate_routes():
    a = st.session_state.waypoint_a
    b = st.session_state.waypoint_b
    obstacles = st.session_state.obstacles
    flight_height = st.session_state.flight_height
    safety_radius = st.session_state.safety_radius
    
    routes = {}
    
    start_point = Point(a['lon'], a['lat'])
    end_point = Point(b['lon'], b['lat'])
    
    direct_distance = haversine(a['lat'], a['lon'], b['lat'], b['lon'])
    direct_route = [(a['lat'], a['lon']), (b['lat'], b['lon'])]
    
    can_fly_direct = True
    direct_line = LineString([(a['lon'], a['lat']), (b['lon'], b['lat'])])
    
    for obs in obstacles:
        obs_polygon = Polygon(obs['coordinates'])
        buffered = obs_polygon.buffer(safety_radius / 111000)
        
        if direct_line.intersects(buffered) and flight_height <= obs['height']:
            can_fly_direct = False
            break
    
    if can_fly_direct:
        routes['最佳航线'] = {'points': direct_route, 'distance': direct_distance, 'color': '#00ff00'}
    else:
        mid_lat = (a['lat'] + b['lat']) / 2
        mid_lon = (a['lon'] + b['lon']) / 2
        
        perp_lat = -(b['lon'] - a['lon'])
        perp_lon = b['lat'] - a['lat']
        perp_len = math.sqrt(perp_lat**2 + perp_lon**2)
        perp_lat /= perp_len
        perp_lon /= perp_len
        
        offset_dist = 0.002
        
        left_mid = (mid_lat + perp_lat * offset_dist, mid_lon + perp_lon * offset_dist)
        right_mid = (mid_lat - perp_lat * offset_dist, mid_lon - perp_lon * offset_dist)
        
        left_route = [(a['lat'], a['lon']), left_mid, (b['lat'], b['lon'])]
        right_route = [(a['lat'], a['lon']), right_mid, (b['lat'], b['lon'])]
        
        left_distance = haversine(a['lat'], a['lon'], left_mid[0], left_mid[1]) + haversine(left_mid[0], left_mid[1], b['lat'], b['lon'])
        right_distance = haversine(a['lat'], a['lon'], right_mid[0], right_mid[1]) + haversine(right_mid[0], right_mid[1], b['lat'], b['lon'])
        
        left_line = LineString([(a['lon'], a['lat']), (left_mid[1], left_mid[0]), (b['lon'], b['lat'])])
        right_line = LineString([(a['lon'], a['lat']), (right_mid[1], right_mid[0]), (b['lon'], b['lat'])])
        
        left_valid = True
        right_valid = True
        
        for obs in obstacles:
            obs_polygon = Polygon(obs['coordinates'])
            buffered = obs_polygon.buffer(safety_radius / 111000)
            
            if left_line.intersects(buffered) and flight_height <= obs['height']:
                left_valid = False
            if right_line.intersects(buffered) and flight_height <= obs['height']:
                right_valid = False
        
        if left_valid:
            routes['向左绕行'] = {'points': left_route, 'distance': left_distance, 'color': '#ff0000'}
        if right_valid:
            routes['向右绕行'] = {'points': right_route, 'distance': right_distance, 'color': '#0000ff'}
        
        if left_valid and right_valid:
            best_route = left_route if left_distance < right_distance else right_route
            best_dist = min(left_distance, right_distance)
            routes['最佳航线'] = {'points': best_route, 'distance': best_dist, 'color': '#00ff00'}
        elif left_valid:
            routes['最佳航线'] = {'points': left_route, 'distance': left_distance, 'color': '#00ff00'}
        elif right_valid:
            routes['最佳航线'] = {'points': right_route, 'distance': right_distance, 'color': '#00ff00'}
    
    if not routes:
        routes['最佳航线'] = {'points': direct_route, 'distance': direct_distance, 'color': '#00ff00'}
    
    st.session_state.routes = routes
    if routes and '最佳航线' in routes:
        st.session_state.selected_route = '最佳航线'

def create_map():
    center_lat = (st.session_state.waypoint_a['lat'] + st.session_state.waypoint_b['lat']) / 2
    center_lon = (st.session_state.waypoint_a['lon'] + st.session_state.waypoint_b['lon']) / 2
    
    m = folium.Map(
        location=[center_lat, center_lon],
        zoom_start=16,
        tiles='https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png',
        attr='OpenStreetMap'
    )
    
    folium.TileLayer(
        tiles='https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
        attr='Esri',
        name='卫星地图',
        overlay=False,
        control=True
    ).add_to(m)
    
    folium.TileLayer(
        tiles='https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png',
        attr='OpenStreetMap',
        name='街道地图',
        overlay=False,
        control=True
    ).add_to(m)
    
    if st.session_state.waypoint_a_set:
        folium.CircleMarker(
            location=[st.session_state.waypoint_a['lat'], st.session_state.waypoint_a['lon']],
            radius=8,
            color='red',
            fill=True,
            fill_color='red',
            popup='起点A'
        ).add_to(m)
    
    if st.session_state.waypoint_b_set:
        folium.CircleMarker(
            location=[st.session_state.waypoint_b['lat'], st.session_state.waypoint_b['lon']],
            radius=8,
            color='green',
            fill=True,
            fill_color='green',
            popup='终点B'
        ).add_to(m)
    
    for i, obs in enumerate(st.session_state.obstacles):
        folium.Polygon(
            locations=[(coord[1], coord[0]) for coord in obs['coordinates']],
            color='red',
            fill=True,
            fill_color='red',
            fill_opacity=0.5,
            popup=f'障碍物{i+1} - 高度: {obs["height"]}米'
        ).add_to(m)
    
    if st.session_state.routes and st.session_state.selected_route:
        route = st.session_state.routes[st.session_state.selected_route]
        folium.PolyLine(
            locations=[(point[0], point[1]) for point in route['points']],
            color=route['color'],
            weight=5,
            opacity=0.8,
            popup=f'{st.session_state.selected_route}: {route["distance"]:.2f}米'
        ).add_to(m)
        
        for j, point in enumerate(route['points']):
            folium.CircleMarker(
                location=[point[0], point[1]],
                radius=5,
                color=route['color'],
                fill=True,
                fill_color=route['color'],
                popup=f'航点{j+1}'
            ).add_to(m)
    
    if st.session_state.flight_status == 'flying' and st.session_state.current_position:
        folium.CircleMarker(
            location=[st.session_state.current_position['lat'], st.session_state.current_position['lon']],
            radius=12,
            color='orange',
            fill=True,
            fill_color='orange',
            popup='无人机位置'
        ).add_to(m)
        
        if st.session_state.routes and st.session_state.selected_route:
            route = st.session_state.routes[st.session_state.selected_route]
            current_idx = st.session_state.current_waypoint
            
            if current_idx > 0 and current_idx < len(route['points']):
                flown_points = route['points'][:current_idx+1]
                folium.PolyLine(
                    locations=[(point[0], point[1]) for point in flown_points],
                    color='#ffff00',
                    weight=8,
                    opacity=1.0,
                    popup='已飞行'
                ).add_to(m)
    
    Draw(
        export=True,
        draw_options={
            'polygon': True,
            'polyline': False,
            'rectangle': False,
            'circle': False,
            'marker': False,
            'circlemarker': False
        }
    ).add_to(m)
    
    folium.LayerControl().add_to(m)
    
    return m

def save_obstacles():
    config = {
        'obstacles': st.session_state.obstacles,
        'saved_at': datetime.now().isoformat()
    }
    with open('obstacle_config.json', 'w', encoding='utf-8') as f:
        json.dump(config, f, ensure_ascii=False, indent=2)

def load_obstacles(file_content):
    try:
        config = json.loads(file_content)
        if 'obstacles' in config:
            st.session_state.obstacles = config['obstacles']
            return True
    except Exception as e:
        st.error(f'加载配置失败: {e}')
    return False

def update_link_status():
    st.session_state.gcs_status['latency'] = random.randint(20, 40)
    st.session_state.gcs_status['packet_loss'] = random.randint(0, 2)
    
    st.session_state.obc_status['latency'] = random.randint(10, 25)
    st.session_state.obc_status['packet_loss'] = random.randint(0, 1)
    
    st.session_state.fcu_status['latency'] = random.randint(5, 15)
    st.session_state.fcu_status['packet_loss'] = random.randint(0, 1)

def main():
    init_session_state()
    
    with st.sidebar:
        st.title('无人机地面站')
        
        st.subheader('导航')
        if st.button('📍 航线规划'):
            st.session_state.page = 'flight_plan'
        if st.button('🎛️ 飞行监控'):
            st.session_state.page = 'flight_monitor'
        
        st.markdown('---')
        
        st.subheader('坐标系设置')
        coord_system = st.radio(
            '选择坐标系',
            ['GCJ-02（高德/百度）', 'WGS-84'],
            index=0 if st.session_state.coord_system == 'GCJ-02' else 1
        )
        if coord_system == 'GCJ-02（高德/百度）':
            st.session_state.coord_system = 'GCJ-02'
        else:
            st.session_state.coord_system = 'WGS-84'
        
        st.markdown('---')
        
        st.subheader('系统状态')
        st.write(f"连接状态: {'🟢' if st.session_state.connection_status == '正常' else '🔴'} {st.session_state.connection_status}")
        st.write(f"起点A: {'✅' if st.session_state.waypoint_a_set else '❌'}")
        st.write(f"终点B: {'✅' if st.session_state.waypoint_b_set else '❌'}")
        st.write(f"障碍物数量: {len(st.session_state.obstacles)}")
        st.write(f"航线数量: {len(st.session_state.routes)}")
    
    if st.session_state.page == 'flight_plan':
        st.header('航线规划')
        
        col1, col2 = st.columns(2)
        
        with col1:
            st.subheader('航点设置')
            
            st.markdown('### 起点A')
            a_lat = st.number_input('纬度A', value=st.session_state.waypoint_a['lat'], step=0.0001, format='%.6f')
            a_lon = st.number_input('经度A', value=st.session_state.waypoint_a['lon'], step=0.0001, format='%.6f')
            
            a_col1, a_col2 = st.columns(2)
            with a_col1:
                if st.button('A纬度+'):
                    st.session_state.waypoint_a['lat'] += 0.0001
            with a_col2:
                if st.button('A纬度-'):
                    st.session_state.waypoint_a['lat'] -= 0.0001
            
            a_col3, a_col4 = st.columns(2)
            with a_col3:
                if st.button('A经度+'):
                    st.session_state.waypoint_a['lon'] += 0.0001
            with a_col4:
                if st.button('A经度-'):
                    st.session_state.waypoint_a['lon'] -= 0.0001
            
            if st.button('设置起点A'):
                st.session_state.waypoint_a = {'lat': a_lat, 'lon': a_lon}
                st.session_state.waypoint_a_set = True
                st.success('起点A设置成功')
            
            st.markdown('---')
            
            st.markdown('### 终点B')
            b_lat = st.number_input('纬度B', value=st.session_state.waypoint_b['lat'], step=0.0001, format='%.6f')
            b_lon = st.number_input('经度B', value=st.session_state.waypoint_b['lon'], step=0.0001, format='%.6f')
            
            b_col1, b_col2 = st.columns(2)
            with b_col1:
                if st.button('B纬度+'):
                    st.session_state.waypoint_b['lat'] += 0.0001
            with b_col2:
                if st.button('B纬度-'):
                    st.session_state.waypoint_b['lat'] -= 0.0001
            
            b_col3, b_col4 = st.columns(2)
            with b_col3:
                if st.button('B经度+'):
                    st.session_state.waypoint_b['lon'] += 0.0001
            with b_col4:
                if st.button('B经度-'):
                    st.session_state.waypoint_b['lon'] -= 0.0001
            
            if st.button('设置终点B'):
                st.session_state.waypoint_b = {'lat': b_lat, 'lon': b_lon}
                st.session_state.waypoint_b_set = True
                st.success('终点B设置成功')
            
            st.markdown('---')
            
            st.subheader('飞行参数')
            flight_height = st.slider('飞行高度 (米)', min_value=10, max_value=200, value=st.session_state.flight_height)
            st.session_state.flight_height = flight_height
            
            safety_radius = st.slider('安全半径 (米)', min_value=1, max_value=50, value=st.session_state.safety_radius)
            st.session_state.safety_radius = safety_radius
        
        with col2:
            st.subheader('障碍物管理')
            
            if st.session_state.obstacles:
                for i, obs in enumerate(st.session_state.obstacles):
                    st.markdown(f'#### 障碍物 {i+1}')
                    new_height = st.number_input(f'高度 (米)', value=obs['height'], min_value=1, max_value=500, key=f'obs_height_{i}')
                    obs['height'] = new_height
                    if st.button(f'删除障碍物 {i+1}', key=f'del_obs_{i}'):
                        st.session_state.obstacles.pop(i)
                        st.experimental_rerun()
            
            st.markdown('---')
            
            col_save, col_load, col_clear = st.columns(3)
            with col_save:
                if st.button('保存障碍物配置'):
                    save_obstacles()
                    st.success('配置已保存')
            
            with col_load:
                uploaded_file = st.file_uploader('加载障碍物配置', type='json')
                if uploaded_file is not None:
                    file_content = uploaded_file.read().decode('utf-8')
                    if load_obstacles(file_content):
                        st.success('配置加载成功')
            
            with col_clear:
                if st.button('清除全部障碍物'):
                    st.session_state.obstacles = []
                    st.success('已清除所有障碍物')
            
            st.markdown('---')
            
            st.subheader('航线生成')
            if st.button('生成航线'):
                if st.session_state.waypoint_a_set and st.session_state.waypoint_b_set:
                    generate_routes()
                    st.success(f'已生成 {len(st.session_state.routes)} 条航线')
                else:
                    st.error('请先设置起点A和终点B')
            
            if st.session_state.routes:
                st.markdown('#### 可用航线')
                for route_name, route_data in st.session_state.routes.items():
                    col_radio, col_dist = st.columns([3, 1])
                    with col_radio:
                        if st.radio('', [route_name], key=f'route_{route_name}'):
                            st.session_state.selected_route = route_name
                    with col_dist:
                        st.write(f'{route_data["distance"]:.2f}米')
        
        st.markdown('---')
        st.subheader('地图预览')
        m = create_map()
        folium_static(m, width=1200, height=600)
    
    elif st.session_state.page == 'flight_monitor':
        st.header('飞行监控')
        
        col1, col2 = st.columns([1, 2])
        
        with col1:
            st.subheader('心跳监测')
            
            if st.session_state.show_timeout_alert:
                st.error('⚠️ 连接超时！心跳包已超过3秒未更新！')
            
            heartbeat_placeholder = st.empty()
            chart_placeholder = st.empty()
            
            if st.session_state.heartbeat_data:
                df = pd.DataFrame(st.session_state.heartbeat_data)
                df['seq'] = df['seq'].astype(int)
                
                heartbeat_placeholder.dataframe(df, use_container_width=True)
                
                chart_data = df[::-1].reset_index(drop=True)
                chart_placeholder.line_chart(chart_data, x='timestamp', y='seq', height=200)
            
            st.markdown('---')
            
            st.subheader('任务控制')
            control_col1, control_col2 = st.columns(2)
            
            with control_col1:
                if st.button('开始任务'):
                    if st.session_state.routes and st.session_state.selected_route:
                        st.session_state.flight_status = 'flying'
                        st.session_state.flight_start_time = time.time()
                        st.session_state.current_waypoint = 0
                        st.session_state.battery = 100
                        route = st.session_state.routes[st.session_state.selected_route]
                        st.session_state.current_position = {'lat': route['points'][0][0], 'lon': route['points'][0][1]}
                        st.success('任务已开始')
                    else:
                        st.error('请先规划航线')
                
                if st.button('暂停'):
                    st.session_state.flight_status = 'paused'
                    st.info('任务已暂停')
            
            with control_col2:
                if st.button('停止'):
                    st.session_state.flight_status = 'idle'
                    st.session_state.current_waypoint = 0
                    st.session_state.flight_start_time = None
                    st.session_state.current_position = None
                    st.warning('任务已停止')
                
                if st.button('重置'):
                    st.session_state.flight_status = 'idle'
                    st.session_state.current_waypoint = 0
                    st.session_state.flight_start_time = None
                    st.session_state.current_position = None
                    st.session_state.battery = 100
                    st.info('系统已重置')
        
        with col2:
            st.subheader('实时监控面板')
            
            if st.session_state.flight_status == 'flying' and st.session_state.routes and st.session_state.selected_route:
                route = st.session_state.routes[st.session_state.selected_route]
                total_waypoints = len(route['points'])
                
                elapsed_time = time.time() - st.session_state.flight_start_time
                speed = 10
                progress = (st.session_state.current_waypoint / (total_waypoints - 1)) * 100 if total_waypoints > 1 else 100
                
                if st.session_state.current_waypoint < total_waypoints - 1:
                    current_lat, current_lon = route['points'][st.session_state.current_waypoint]
                    next_lat, next_lon = route['points'][st.session_state.current_waypoint + 1]
                    dist_to_next = haversine(current_lat, current_lon, next_lat, next_lon)
                    
                    if elapsed_time > 0:
                        avg_speed = (haversine(route['points'][0][0], route['points'][0][1], current_lat, current_lon)) / elapsed_time
                    else:
                        avg_speed = 0
                    
                    st.session_state.battery = max(0, 100 - elapsed_time / 60)
                    
                    if dist_to_next < speed * 0.5:
                        st.session_state.current_waypoint += 1
                        if st.session_state.current_waypoint < total_waypoints:
                            st.session_state.current_position = {'lat': route['points'][st.session_state.current_waypoint][0], 'lon': route['points'][st.session_state.current_waypoint][1]}
                
                remaining_dist = route['distance'] * (1 - progress / 100)
                eta = timedelta(seconds=remaining_dist / speed)
                
                metric_cols = st.columns(4)
                with metric_cols[0]:
                    st.metric('当前航点', f'{st.session_state.current_waypoint + 1}/{total_waypoints}')
                with metric_cols[1]:
                    st.metric('飞行速度', f'{speed} m/s')
                with metric_cols[2]:
                    st.metric('已用时间', str(timedelta(seconds=int(elapsed_time))))
                with metric_cols[3]:
                    st.metric('剩余距离', f'{remaining_dist:.1f}米')
                
                metric_cols2 = st.columns(3)
                with metric_cols2[0]:
                    st.metric('预计到达', str(eta))
                with metric_cols2[1]:
                    st.metric('电量', f'{st.session_state.battery:.0f}%')
                with metric_cols2[2]:
                    st.metric('任务进度', f'{progress:.1f}%')
                
                if st.session_state.current_waypoint >= total_waypoints - 1:
                    st.session_state.flight_status = 'completed'
                    st.success('任务已完成！')
            else:
                st.info('等待任务开始...')
        
        st.markdown('---')
        
        col_left, col_right = st.columns(2)
        
        with col_left:
            st.subheader('实时飞行地图')
            m = create_map()
            folium_static(m, width=600, height=400)
        
        with col_right:
            st.subheader('通信链路状态')
            
            update_link_status()
            
            st.markdown('#### 地面站 (GCS)')
            gcs_color = '🟢' if st.session_state.gcs_status['status'] == 'online' else '🔴'
            st.write(f'状态: {gcs_color} {st.session_state.gcs_status["status"]}')
            st.write(f'延迟: {st.session_state.gcs_status["latency"]} ms')
            st.write(f'丢包率: {st.session_state.gcs_status["packet_loss"]}%')
            
            st.markdown('#### 机载计算机 (OBC)')
            obc_color = '🟢' if st.session_state.obc_status['status'] == 'online' else '🔴'
            st.write(f'状态: {obc_color} {st.session_state.obc_status["status"]}')
            st.write(f'延迟: {st.session_state.obc_status["latency"]} ms')
            st.write(f'丢包率: {st.session_state.obc_status["packet_loss"]}%')
            
            st.markdown('#### 飞控 (FCU)')
            fcu_color = '🟢' if st.session_state.fcu_status['status'] == 'online' else '🔴'
            st.write(f'状态: {fcu_color} {st.session_state.fcu_status["status"]}')
            st.write(f'延迟: {st.session_state.fcu_status["latency"]} ms')
            st.write(f'丢包率: {st.session_state.fcu_status["packet_loss"]}%')
    
    if st.session_state.page == 'flight_monitor':
        generate_heartbeat()
        check_connection_timeout()

if __name__ == '__main__':
    main()