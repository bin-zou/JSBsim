#ifndef JSBSIM_HPP_
#define JSBSIM_HPP_
//苏联系
#define JSB_API __declspec(dllexport)

typedef struct{
	double Left_Elevator;			/*[左升降舵偏转指令][-1,1]*/
	double Right_Elevator;			/*[右升降舵偏转指令][-1,1]*/
	double Left_Aileron;			/*[左副翼偏转指令][-1,1]*/
	double Right_Aileron;			/*[右副翼偏转指令][-1,1]*/ 
	double Left_Flap;				/*[左襟翼偏转指令][-1,1]*/
	double Right_Flap;				/*[右襟翼偏转指令][-1,1]*/
	double Rudder;					/*[方向舵偏转指令][-1,1]*/
	double SpeedBrake;			    /*[减速板偏转指令][-1,1]*/
	double Spoilers;				/*[扰流板偏转指令][-1,1]*/

	double Throttle;				/*[发动机油门开度][0,1]*/
	double LGearBrk;				/*[左主起落架刹车][0-1]*/
	double RGearBrk;				/*[右主起落架刹车][0-1]*/
	double RetrctGear;				/*[起落架状态][0-收回，1-放下]*/   
	double Ftaxi;					/*[转向轮转向角][-1，1]*/
}ModelInput;						/*飞行器输入结构体*/

typedef struct{
	double V_east;				/*[地理系下东向速度][m/s]*/
	double V_north;				/*[地理系下北向速度][m/s]*/
	double V_up;				/*[地理系下天向速度][m/s]*/
	double Wx_body;				/*[滚转角速度][deg/s]*/
	double Wy_body;				/*[偏航角速度][deg/s]*/
	double Wz_body;				/*[俯仰角速度][deg/s]*/
	double Theta_euler;			/*[俯仰角][deg]*/
	double Gama_euler;			/*[滚转角][deg]*/
	double Psi_euler;			/*[真航向][deg]指北顺时针0-360*/
	double Latitude;			/*[地理纬度][deg]*/
	double Longitude;			/*[地理经度][deg]*/
	double Altitude;			/*[海拔高度][m]*/
}ModelInitialState;				/*初始化输入的变量*/

typedef struct{
	double Mass_total;			/*[当前总质量][Kg]*/
	double I_xx;				/*[X轴转动惯量][Kgm^2]*/
	double I_yy;				/*[Y轴转动惯量][Kgm^2]*/
	double I_zz;				/*[Z轴转动惯量][Kgm^2]*/
	double I_xy;				/*[XY轴转动惯量][Kgm^2]*/
	double Xcg;					/*[实际重心X值][m]*/
	double Ycg;					/*[实际重心Y值][m]*/
	double Zcg;					/*[实际重心Z值][m]*/
}MassInertia;					/*刚体质量和转动惯量结构体*/

typedef struct {
	double Theta_euler;			/*[俯仰角][deg]*/
	double Gama_euler; 			/*[滚转角][deg]*/
	double Psi_euler;			/*[真航向][deg]指北顺时针0-360*/

	double Wx_body;				/*[机体X轴角速度][deg/s]*/			
	double Wy_body;				/*[机体Y轴角速度][deg/s]*/ 
	double Wz_body;				/*[机体Z轴角速度][deg/s]*/

	double Vx_body;				/*[机体X轴速度][m/s]*/ 
	double Vy_body;				/*[机体Y轴速度][m/s]*/ 
	double Vz_body;				/*[机体Z轴速度][m/s]*/

	double Ax_body;				/*[机体X轴加速度][m/s^2]*/ 
	double Ay_body;				/*[机体Y轴加速度][m/s^2]*/ 
	double Az_body;				/*[机体Z轴加速度][m/s^2]*/  

	double Vt; 					/*[空速][m/s]*/
	double Vi; 					/*[指示空速][m/s]*/
	double Vd;					/*[地速][m/s]*/ 

	double Alpha_deg; 			/*[迎角][deg]*/
	double Beta_deg;			/*[侧滑角][deg]*/ 
	double Psi_track;			/*[航迹方位角][deg]*/		//

	double V_east;				/*[地理系下东向速度][m/s]*/
	double V_north;				/*[地理系下北向速度][m/s]*/
	double V_up;				/*[地理系下天向速度][m/s]*/

	double Latitude;			/*[地理纬度][deg]*/
	double Longitude;			/*[地理经度][deg]*/
	double Altitude;			/*[海拔高度][m]*/

	double Alt_ground;			/*[地面高度][m]*/		//
	double Mach_number;			/*[马赫数][--]*/		//
	double Qbar;				/*[动压][Pa]*/				//
}ModelOutput;					/*输出状态结构体*/

typedef struct {
	double SoundSpeed;			/*[声速][m/s]*/
	double TotalPressure;		/*[总压][Pa]*/
	double Temperature;			/*[大气温度][摄氏度]*/
	double TotalTemperature;	/*[总温度/等熵流量][摄氏度]*///tat = Temperature*(1 + 0.2*Mach*Mach)

	double Gama_vert;			/*[航迹倾斜角][deg]*/
	double Density;				/*[大气密度][kg/m^3]*/
	double GAceel;				/*[重力加速度][m/s^2]*/

	double Nx_body;				/*[机体X轴过载][--]*/
	double Ny_body;				/*[机体Y轴过载][--]*/
	double Nz_body;				/*[机体Z轴过载][--]*/
	double Nlf;					/*[法向过载][--]*/
	double Alt_Terrain;			/*[地形高度][]*/

	double Forces_Total[3];		/*[机体系三轴合力][N][推力、气动力、起落架]*/
	double Moments_Total[3];	/*[机体系三轴合力矩][N*m][推力、气动力、起落架]*/
	double Forces_Aero[3];		/*[机体系三轴合力][N][推力和气动力]*/
	double Moments_Aero[3];		/*[机体系三轴合力矩][N*m][推力和气动力]*/
}ModelOtherState;				/*附加状态结构体*/

typedef struct {
	int		TouchFlag[3];		/*[三个起落架触地标志][1-触地]*//*顺序与配置文件相同，0-前起；1-左起；2-右起*/
	int		TouchingFlag;		/*[飞机触地标志][1-触地]*/
	int		DamageState;		/*[飞机安全状态][0-安全，1-受损]*/
	int		GearStateF;		    /*[前起落架收放状态][1-放下，0-收起]*/
	double	GearDirectionF;		/*[前轮转向角][deg]*/
	double  CompressLength[3];	/*[压缩长度][m]*/
	double  CompVelocity[3];	/*[压缩速度][m/s]*/
	double  CompForce[3];		/*[压缩力][N]*/

	double  ContactForceF[3];   /*[前起落架对机体作用力][N][0-支撑力，1-阻力，2-侧力]*/
	double  ContactForceL[3];   /*[前起落架对机体作用力][N][0-支撑力，1-阻力，2-侧力]*/
	double  ContactForceR[3];   /*[前起落架对机体作用力][N][0-支撑力，1-阻力，2-侧力]*/

	double LocationF[3];	/*[前起落架在机体系下位置][m][苏联机体系]*/
	double LocationL[3];	/*[左起落架在机体系下位置][m][苏联机体系]*/
	double LocationR[3];    /*[右起落架在机体系下位置][m][苏联机体系]*/
}AircraftModelGearState;				/*输出状态结构体*/

typedef struct {
	double Alpha_dot;			/*[迎角变化率][deg/s]*/
	double Beta_dot;			/*[侧滑角变化率][deg/s]*/
	double Vt_dot;				/*[真空速变化率][m/s^2]*/
	double Theta_dot;			/*[俯仰角变化率][deg/s]*/
	double Gama_dot; 			/*[滚转角变化率][deg/s]*/
	double Psi_dot;				/*[真航向变化率][deg/s]*/
	double Wx_dot_body;			/*[机体X轴角速度变化率][deg/s^2]*/			
	double Wy_dot_body;			/*[机体Y轴角速度变化率][deg/s^2]*/ 
	double Wz_dot_body;			/*[机体Z轴角速度变化率][deg/s^2]*/
//	double Vx_dot_body;			/*[机体X轴速度变化率][m/s^2]*/		未赋值变量
//	double Vy_dot_body;			/*[机体Y轴速度变化率][m/s^2]*/		未赋值变量
//	double Vz_dot_body;			/*[机体Z轴速度变化率][m/s^2]*/		未赋值变量
	double V_dot_east;			/*[地理系下东向速度变化率][m/s^2]*/
	double V_dot_north;			/*[地理系下北向速度变化率][m/s^2]*/
	double V_dot_up;			/*[地理系下天向速度变化率][m/s^2]*/
	double Lat_dot_centre;		/*[地心系纬度变化率][deg/s]*/
	double Lon_dot_centre;		/*[地心系经度变化率][deg/s]*/
	double Alt_dot_centre;		/*[地心系高度变化率][m/s]*/
}ModelDerivative;				/*输出状态导数结构体*/

typedef struct {
	double DeltaXcg;			/*[质心位置X轴不确定性][m]*/
	double DeltaYcg;			/*[质心位置X轴不确定性][m]*/
	double DeltaZcg;			/*[质心位置X轴不确定性][m]*/

	double DeltaDrag;			/*[阻力不确定性系数][--]*/
	double DeltaLift;			/*[升力不确定性系数][--]*/
	double DeltaSide;			/*[侧力不确定性系数][--]*/

	double DeltaRoll;			/*[滚转力矩不确定性系数][--]*/
	double DeltaYaw;			/*[偏航力矩不确定性系数][--]*/
	double DeltaPitch;			/*[俯仰力矩不确定性系数][--]*/

	double DeltaThrust;			/*[推力不确定性系数][--]*/
	double DeltaDensity;		/*[大气密度不确定系数][--]*/
}AeroUncertain;					/*不确定性结构体*/

typedef struct{
	int    rolling_type;        /*[跑道类型][0-典型跑道，1-光滑跑道，2-粗糙跑道]*/
	double max_steer;			/*[最大转向角][deg]*/
	double LocationF[3];	    /*[前轮与地面接触点位置(结构系)][M]*/
	double LocationL[3];	    /*[左轮与地面接触点位置(结构系)][M]*/
	double LocationR[3];	    /*[右轮与地面接触点位置(结构系)][M]*/
}AircraftGearStruct;					/*起落架特性参数结构体*/			


/*****************************************************************************/
typedef struct{
	double bias;					/*[偏置系数][--]*/
	double gain;					/*[增益系数][--]*/
	double drift_rate;				/*[漂移速率][--]*/
	double lag;						/*[滞后特性系数][--]*/
	double delay_time;				/*[延时时间][s]*/

	double clipmax;					/*[测量上限][--]*/
	double clipmin;					/*[测量下限][--]*/

	int	   bits;					/*[量化级][--]*/
	double min;						/*[量化最小值][--]*/
	double max;						/*[量化最大值][--]*/

	double noise_variance;			/*[噪声离散系数][--]*/
	int    distribution_type;		/*[噪声分布类型][0-均匀分布,1-高斯分布]*/
	int    noise_type;				/*[噪声种类][0-乘性噪声，1-加性噪声]*/
}SensorCharaStruct;					/*传感器特性参数结构体*/

typedef struct{
	double Orientation[3];			/*[[角加速度陀螺相对于机体系(苏联系)的安装角
									[0]=滚转角,[1]=偏航角,[2]=俯仰角][deg]*/
	SensorCharaStruct gyrodWx;		/*[角加速度陀螺X轴的特性参数结构体][--]*/		//滚转
	SensorCharaStruct gyrodWy;		/*[角加速度陀螺Y轴的特性参数结构体][--]*/		//偏航
	SensorCharaStruct gyrodWz;		/*[角加速度陀螺Z轴的特性参数结构体][--]*/		//俯仰
}AccelGyroSensorStruct;				/*角加速度陀螺参数结构体*/

typedef struct{
	double Orientation[3];			/*[加速度计相对于机体系(苏联系)的安装角
									[0]=滚转角,[1]=偏航角,[2]=俯仰角][deg]*/
	double Location[3];				/*[位置(结构系)][m]*/
	SensorCharaStruct accelerAx;	/*加速度计X轴方向的特性参数结构体*/
	SensorCharaStruct accelerAy;	/*加速度计X轴方向的特性参数结构体*/
	SensorCharaStruct accelerAz;	/*加速度计X轴方向的特性参数结构体*/
}AccelerSensorStruct;				/*加速度计参数结构体*/

typedef struct{
	double Orientation[3];			/*[磁力计相对于机体系(苏联系)的安装角
									[0]=滚转角,[1]=偏航角,[2]=俯仰角][deg]*/
	double Location[3];				/*[位置（结构系）][m]*/
	SensorCharaStruct magMx;		/*[磁力计的特性参数结构体][--]*/
	SensorCharaStruct magMy;		/*[磁力计的特性参数结构体][--]*/
	SensorCharaStruct magMz;		/*[磁力计的特性参数结构体][--]*/
}MagSensorStruct;					/*磁力计参数结构体*/

typedef struct{
	double bandwidth;				/*[带宽频率][rad/s]*/	
	double deadband_width;			/*[死区宽度][deg或m]*/
	double delay_time;				/*[延时时间][s]*/                                  
	double rate_limit;				/*[速率限幅][deg/s或m/s]*/
	double position_min;			/*[位置下限][deg或m]*/
	double position_max;			/*[位置上限][deg或m]*/
}ActuatorCharaStruct;				/*执行机构特性参数结构体*/

/************************************  配平线性化使用  ********************************************/
typedef struct
{
	double position[3];				/*[经纬高位置信息][deg、deg、m]*/
    double velocity[3];				/*[东北天向速度][m/s]*/
    double angularVelocityBCS[3];	/*[滚转偏航俯仰角速度][deg/s]*/
    double attitude[3];				/*[滚转航向俯仰角度][deg]*/

}AirplaneModelState;				/*配平线性化状态量结构体*/

typedef struct {

	double Vt; 						/*[空速][m/s]*/
	double alpha_deg; 				/*[迎角][deg]*/
	double Theta_euler;				/*[俯仰角][deg]*/

	double Wz_body;					/*[俯仰角速度][deg/s]*/  //欧美系 Q
	double beta_deg;				/*[侧滑角][deg]*/
	double Gama_euler; 				/*[滚转角][deg]*/      //phi

	double Wx_body;					/*[滚转角速度][deg/s]*/		//    P	
	double Psi_euler;				/*[真航向][deg]指北顺时针0-360*/
	double Wy_body;					/*[偏航角速度][deg/s]*/       //R
		
	double Latitude;				/*[地理纬度][deg]*/
	double Longitude;				/*[地理经度][deg]*/
	double Altitude;				/*[地理高度][m]*/

	double Vx_body;					/*[机体X轴速度][m/s]*/ 
	double Vy_body;					/*[机体Y轴速度][m/s]*/ 
	double Vz_body;					/*[机体Z轴速度][m/s]*/

	double PitchTrim;				/*[俯仰配平指令][--]*/

}TrimModelOutput;					/*配平结果状态空间结构体*/


/*************************************  基本仿真函数  *********************************************/
JSB_API void JSB_CreateAirplane(void);
/*读取XML文件创建飞机模型*/

JSB_API void JSB_DeleteAirplane(void);
/*删除飞机模型*/

JSB_API void JSB_SetInitialState(ModelInitialState X0);
/*初始化仿真模型库X0飞行状态*/

JSB_API double JSB_SimUpdate(double time);
/*模型解算更新，time单位为：秒*/

JSB_API void JSB_SimReset(void);
/*重置飞行状态*/

JSB_API void JSB_SetModelInput(ModelInput U);
/*设置模型输入参数U*/

JSB_API void JSB_GetModelOutput(ModelOutput *Y);
/*获得模型状态量*/

JSB_API void JSB_GetModelDerivative(ModelDerivative *D);
/*获得模型状态变化量*/

JSB_API void JSB_GetModelAircraftGearState(AircraftModelGearState *G);
/*获得模型起落架状态量*/

JSB_API void JSB_GetModelOtherState(ModelOtherState *Other);
/*获得模型附加状态量*/

/************************************  力和力矩接口函数  *******************************************/

JSB_API void JSB_SetForcesAndMoment(double Total_FM[],int Flag);
/*计算气动力和发动机产生的气流系力和力矩，并加入模型，Total_FM[7]表示输入力和力矩的坐标系，1-气流系，0-机体系*/

JSB_API void JSB_SetAeroDynamicData(void (*AeroFunction)(double [],double [],double [],double [],int *flag));
/*函数指针调用，若不执行，可以直接调用力和力矩接口函数*/

/***************************************** 起落架相关 *******************************************/
JSB_API int  JSB_IsTouchingGround(void);             
/*输出飞机触地标志*/

JSB_API int  JSB_GetDamageState(void);
/*输出飞机安全状态*/

JSB_API void JSB_GetForceAtContact(int idx, double Force[3]);    
/*输出起落架与地面接触力*/

JSB_API void JSB_SetRunway(double Lat, double Lon, double Alt, double Psi);
/*设置跑道参数*/

JSB_API double JSB_GetFGearDirection(void);
/*输出前起落架轮子转向角*/

JSB_API void JSB_SetFirctionFactor(double sta,double rol);
/*设置跑道静摩擦和滚动摩擦系数*/

JSB_API void JSB_GreateAircraftGear(AircraftGearStruct gear);  						
/*创建起落架并设置起落架特性参数*/

/***********************************   质量特性函数  **************************************/
JSB_API void  JSB_SetMassInertia(MassInertia MassIner);
/*设置飞机当前时刻的空重、油量、转动惯量、质心位置*/

JSB_API void  JSB_GetMassInertia(MassInertia *MassIner);
/*获取飞机当前时刻的总质量、转动惯量、质心位置*/


/*********************************  风场函数  ****************************************************/
JSB_API void  JSB_SetWindVelocityInENU(double Mag_east, double Mag_north, double Mag_up);
/*加载东北天系下常值风*/

JSB_API void  JSB_SetWindVelocity(double Mag,double Psi,double Mag_up);
/*设置常值风(来流，0度对应从北方吹来的风)*/

JSB_API void  JSB_SetTurbulence(int Strength);
/*加载紊流风*/

JSB_API void  JSB_SetGustInBody(double T1,double T2,double Mag_X, double Mag_Y, double Mag_Z);
/*设置机体系下阵风*/

JSB_API void  JSB_SetGustInWind(double T1,double T2,double Mag_X, double Mag_Y, double Mag_Z);
/*设置气流系下阵风*/

JSB_API void  JSB_SetGustInENU(double T1,double T2,double Mag_east, double Mag_north, double Mag_up);
/*设置东北天系下阵风*/

JSB_API void  JSB_SetGust (double T1,double T2,double Mag, double Psi, double Mag_up);
/*设置阵风*/


/**************************************  不确定性函数 （待完善）  *****************************************************/
JSB_API void JSB_SetAeroUncertain(AeroUncertain Unc);
/*设置仿真过程中的气动和推力不确定性*/

/**************************************传感器执行机构相关函数*************************************************/
JSB_API void JSB_CreateSensor(int i);
/*创建传感器*/

JSB_API void JSB_SetSensorAttr(int i,SensorCharaStruct SensorChara);											
/*设置传感器特性参数*/

JSB_API void JSB_SetSensorIn(int i,double input);											
/*设置传感器输入*/

JSB_API double JSB_GetSensorOut(int i);         	
/*获取传感器输出*/

JSB_API void JSB_CreateAccelGyro(void);
/*创建角加速度陀螺*/

JSB_API void JSB_SetAccelGyroAttr(AccelGyroSensorStruct accelgyroSensor);
/*设置角加速度陀螺特性参数*/

JSB_API void JSB_GetAccelGyroOut(double * dWx,double * dWy,double * dWz);     
/*获取角加速度陀螺输出*/

JSB_API void JSB_CreateAccelerometer(void);
/*创建加速度计*/

JSB_API void JSB_SetAccelerometerAttr(AccelerSensorStruct accelerSensor);       
/*设置加速度计特性参数*/

JSB_API void JSB_GetAccelerometerOut(double * Ax,double * Ay,double *Az);		
/*获取加速度计输出*/

JSB_API void JSB_CreateMagnetometer(void);
/*创建磁力计*/

JSB_API void JSB_SetMagnetometerAttr(MagSensorStruct magSensor);       						
/*设置磁力计特性参数*/

JSB_API void JSB_GetMagnetometerOut(double *Psi,double *magvar);       							
/*获取磁力计输出*/

JSB_API void JSB_CreateActuator(int i);
/*创建执行机构*/

JSB_API void JSB_SetActuatorAttr(int i,ActuatorCharaStruct ActuatorChara);        							
/*设置执行机构特性参数*/

JSB_API void JSB_SetActuatorIn(int i,double input);       
/*设置执行机构输入*/

JSB_API double JSB_GetActuatorOut(int i);       
/*获取执行机构输出*/

/************************************  配平线性化函数  *************************************/
JSB_API void JSB_AirplaneTrim(double H,double Vup,double Vnorth,double errorThreshold);
/*配平函数 */

JSB_API void  JSB_GetPilotInputData( ModelInput *TrimInput);
/*获取舵面和油门输入*/

JSB_API void   JSB_GetAirplaneModelState(AirplaneModelState *state,int flag);
/*获取仿真状态量*/

JSB_API void   JSB_SetAirplaneModelState(AirplaneModelState state,int flag);
/*设置仿真状态量的值*/

JSB_API void JSB_GetTrimModelState(TrimModelOutput *TrimData);
/*获取配平线性化状态量*/

/*****************************   JSBSim线性化方法，暂不可用***********************************/
JSB_API void  JSB_Linearization(double A[12][12],double B[12][4],double C[12][12],double D[12][4]);
/*线性化函数，暂不可用*/

JSB_API void JSB_OutputABCD(double A[12][12],double B[12][4],double C[12][12],double D[12][4]);
/*输出线性化结果矩阵到文本中*/


/************************************** 其它函数 *****************************************/

JSB_API double JSB_mexTest(void);
/* MATLAB的CMEX方法测试函数，return 110*/

JSB_API double JSB_GetFixedDeltaTime (void);
/*获取仿真步长*/


#endif