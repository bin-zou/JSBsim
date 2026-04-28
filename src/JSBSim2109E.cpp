
#include <stdio.h>
#include <ostream>
#include "math.h"
#include "FGFDMExec.h"
#include "FGJSBBase.h"
/*无人机气动数据和发动机推力数据插值代码，C语言编写*/

#include "initialization/FGInitialCondition.h"
#include "initialization/FGTrim.h"
#include "initialization/FGLinearization.h"

#include "models/FGModel.h"
#include "models/FGAircraft.h"
#include "models/FGFCS.h"
#include "models/FGPropagate.h"
#include "models/FGAuxiliary.h"
#include "models/FGAuxiliary.h"
#include "models/FGInertial.h"
#include "models/FGAtmosphere.h"
#include "models/FGMassBalance.h"
#include "models/FGAerodynamics.h"
#include "models/FGLGear.h"
#include "models/FGGroundReactions.h"
#include "models/FGPropulsion.h"
#include "models/atmosphere/FGWinds.h"
#include "models/propulsion/FGEngine.h"
#include "models/propulsion/FGPiston.h"
#include "models/propulsion/FGTurbine.h"
#include "models/propulsion/FGTurboProp.h"
#include "models/propulsion/FGRocket.h"
#include "models/propulsion/FGElectric.h"
#include "models/propulsion/FGNozzle.h"
#include "models/propulsion/FGPropeller.h"
#include "models/propulsion/FGRotor.h"
#include "models/propulsion/FGTank.h"
#include "models/FGAccelerations.h"

/*
*********************************************************************************************
函数功能：将C++代码放到C语言环境下使用
*********************************************************************************************
*/
extern "C"{

#include "JSBSim2109E.h"

};

/*
*********************************************************************************************
变量功能：宏定义可能使用的单位转换系数，定义可能使用的变量
*********************************************************************************************
*/
#define RAD_TO_DEG 57.295779513082320876798154814105				//弧度到度的转化
#define DEG_TO_RAD 0.017453292519943295769236907684886				//度到弧度的转化
#define RAD_TO_RPM 9.54929658551                                    //转 每分
#define M_TO_FT    3.2808399										//米到英尺的转化
#define FT_TO_M    0.3048                                           //英尺到米的转换
#define N_TO_LBS    0.2248											//牛顿到磅的转换
#define NM_TO_LBSFT    0.737532809                                  //力矩单位转换
#define Psf_TO_Pa 47.8802569										//压强的变换
#define Tick	0.005												//迭代步长[s]

static double MeanWind[3];
static double Runway[4];
static double Wind_Flag;
static double direction ,speed,verticalspeed;

double FMAeroData[20]={0};		/*气动数据力和力矩*/
double ControlInput[20]={0};	/*模型输入量*/
double ModelState[20]={0};		/*模型状态量*/
double Uncertain[20]={0};		/*不确定性系数*/
int AeroFlag = 0;					/*气动坐标系*/

void (*AeroDynamicCompute)(double [],double [],double [],double [],int *flag);//函数指针，用来调用外部气动数据计算函数

//仿真函数，不开放给用户，在此声明
JSB_API void JSB_AeroUpdate(void);
/*气动数据加入模型内部*/

namespace JSBSim {
	class FGAtmosphere;
	class FGWinds;
	class FGFCS;
	class FGPropulsion;
	class FGMassBalance;
	class FGAerodynamics;
	class FGInertial;
	class FGAircraft;
	class FGPropagate;
	class FGAuxiliary;
	class FGOutput;
	class FGInitialCondition;
	class FGLocation;
	class FGAccelerations;
	class FGTrim;
	class FGLinearization;

	class FGSensor;
	class FGGyro;
	class FGAccelerometer;
	class FGActuator;
	

	class FGLGear;		//yzq
}

using namespace JSBSim;

JSBSim::FGFDMExec *FDMExec;

std::shared_ptr<JSBSim::FGInitialCondition> fgic;
std::shared_ptr<JSBSim::FGAtmosphere>      Atmosphere;
std::shared_ptr<JSBSim::FGWinds>           Winds;
std::shared_ptr<JSBSim::FGFCS>             FCS;
std::shared_ptr<JSBSim::FGPropulsion>      Propulsion;
std::shared_ptr<JSBSim::FGMassBalance>     MassBalance;
std::shared_ptr<JSBSim::FGAircraft>        Aircraft;
std::shared_ptr<JSBSim::FGPropagate>       Propagate;
std::shared_ptr<JSBSim::FGAuxiliary>       Auxiliary;
std::shared_ptr<JSBSim::FGAerodynamics>    Aerodynamics;
std::shared_ptr<JSBSim::FGGroundReactions> GroundReactions;
std::shared_ptr<JSBSim::FGInertial>        Inertial;
std::shared_ptr<JSBSim::FGAccelerations>   Accelerations;
std::shared_ptr<JSBSim::FGLinearization>   Linear;

JSBSim::FGSensor**         fgSensor;        // yzq
JSBSim::FGGyro**           fgGyro;
JSBSim::FGAccelerometer**  fgAccelerometer;
JSBSim::FGMagnetometer**   fgMagnetometer;
JSBSim::FGActuator**       fgActuator;

JSBSim::FGLGear**          fgLGear;      //修改为智能指针

int  mat_find (double A[],double X,int len)
{
    int result=0;
    int i,P_Start,P_End;
	
    if (A[0] < A[len-1]) {           
        P_Start=0;    
        P_End=len;
		
        if (X < A[0])            result = 0;        
        else if (X < A[len-1]) {
            if (X >= A[len/2])   P_Start = len/2;
            else                 P_End   = len/2+1;
			
            for (i=P_Start; i<P_End; i++) {
                if (X < A[i]) {  result = i-1;  break; }
            }
        }
        else                     result = len-2;
    }
    else {                
        P_Start=len-1; P_End=0; 
		
        if      (X >= A[0])      result = 0;
        else if (X > A[len-1]) {
            if (X > A[len/2]) P_Start = len/2+1;
            else              P_End   = len/2;
			
            for (i=P_Start; i>=P_End; i--) {
                if (X <= A[i]) { result = i; break; }
            }
        }
        else                    result = len-2;
    }
    return (result);
}


double  mat_IntP1 (double* A, double Dim1[], int Len1, double X1)
{
    int     r;
    double  DA, Y;
	
    r = mat_find(Dim1,X1,Len1);
    DA = (X1-Dim1[r])/(Dim1[r+1]-Dim1[r]);
    Y = A[r] + (A[r+1]-A[r])*DA;     return (Y);
}
/******************************************************  基本仿真函数  **********************************************************/

/*
*********************************************************************************************
函数名称：JSB_CreateAirplane
函数功能：创建特定飞机模型，读取模型配置文件(.XML)，读取路径固定
输入参数：无
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_CreateAirplane(void)	//Application Programming Interface,应用程序编程接口
{
	FDMExec->SetDebugLevel(0);  //选择Debug等级，0 为不输出基本信息

	FDMExec = new JSBSim::FGFDMExec();				//创建飞机模型
	fgic			= FDMExec->GetIC();				
	FCS				= FDMExec->GetFCS();
	Atmosphere		= FDMExec->GetAtmosphere();
	MassBalance		= FDMExec->GetMassBalance();
	Propulsion		= FDMExec->GetPropulsion();		//数据传递
	Aircraft		= FDMExec->GetAircraft();
	Auxiliary		= FDMExec->GetAuxiliary();
	Propagate		= FDMExec->GetPropagate();
	Accelerations   = FDMExec->GetAccelerations();
	GroundReactions = FDMExec->GetGroundReactions();
	Winds			= FDMExec->GetWinds();

	//FDMExec->LoadModel("JSBSim");//"JSBSim" 完全封装的配置文件

	// Aircraft->pf = JSB_AeroUpdate; //函数指针
	FDMExec->CreateProrulsion();   //创建发动机，传递配平中的发动机指令值，为了去掉XML文件中的发动机部分
	FDMExec->Setdt(Tick);
}

/*
*********************************************************************************************
函数名称：JSB_DeleteAirplane
函数功能：删除已创建的飞机模型
输入参数：无
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_DeleteAirplane(void)
{
	delete FDMExec;
}

/*
*********************************************************************************************
函数名称：JSB_SetInitialState
函数功能：设置飞机初始状态信息
输入参数：ModelInitialState结构体
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_SetInitialState (ModelInitialState X0)
{
	fgic->SetTerrainElevationFtIC(Runway[2]*M_TO_FT);  //地形海拔,英尺

	fgic->SetLatitudeDegIC(X0.Latitude);
	fgic->SetLongitudeDegIC(X0.Longitude);	
	fgic->SetAltitudeASLFtIC((X0.Altitude+1.56)*M_TO_FT);//海拔高度 加上重心高度1.56m

	fgic->SetVEastFpsIC(X0.V_east*M_TO_FT);
	fgic->SetVNorthFpsIC(X0.V_north*M_TO_FT);
	fgic->SetVDownFpsIC(-X0.V_up*M_TO_FT);	

	fgic->SetThetaDegIC(X0.Theta_euler);        //俯仰角
	fgic->SetPsiDegIC(X0.Psi_euler);		
	fgic->SetPhiDegIC(X0.Gama_euler);

	fgic->SetPRadpsIC(X0.Wx_body*DEG_TO_RAD);  //P roll
	fgic->SetQRadpsIC(X0.Wz_body*DEG_TO_RAD);  //Q pitch
	fgic->SetRRadpsIC(-X0.Wy_body*DEG_TO_RAD);  //R yaw

	fgic->SetWindNEDFpsIC(0.0,0.0,0.0);
	FDMExec->RunIC();
}

/*
*********************************************************************************************
函数名称：JSB_SimUpdate
函数功能：按仿真步长T迭代更新飞机的状态信息
输入参数：仿真步长T，单位：秒
返回参数：无
*********************************************************************************************
*/
JSB_API double JSB_SimUpdate (double time)
{
	double Sim_time;

	fgic->SetTerrainElevationFtIC(Runway[2]*M_TO_FT);
	FDMExec->Setdt(time);
	FDMExec->Run();
	Sim_time = FDMExec->GetDeltaT();

	return Sim_time;
}

/*
*********************************************************************************************
函数名称：JSB_SimReset
函数功能：重置飞机初始状态信息
输入参数： 无
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_SimReset (void)
{/*@param u, v, w, p,q,r,alf,beta,phi,theta,psi,lat,lon,alt,gamma*/	
	fgic->ResetIC(0.0,0.0,0.0,0.0,0.0,//重置状态量
		          0.0,0.0,0.0,0.0,0.0,
	              0.0,0.0,0.0,0.0,0.0);

	MeanWind[0]=MeanWind[1]=MeanWind[2]=0;
	fgic->SetWindNEDFpsIC(MeanWind[0],MeanWind[1],MeanWind[2]);

	FDMExec->RunIC();
}

/*
*********************************************************************************************
函数名称：JSB_SetModelInput
函数功能：设置飞机此时输入量信息
输入参数： ModelInput结构体，JSBSim使用无量纲系数
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_SetModelInput(ModelInput U)
{
	int i=0,j=0;
	//U.Ftaxi=-U.Ftaxi;

	FCS->SetDeCmd(U.Left_Elevator);
	ControlInput[1] = U.Right_Elevator;
	FCS->SetDaCmd(U.Left_Aileron);
	ControlInput[3] = U.Right_Aileron;
	FCS->SetDfCmd(U.Left_Flap); 
	ControlInput[5] = U.Right_Flap;	

	FCS->SetDrCmd(U.Rudder);
	FCS->SetDsbCmd(U.SpeedBrake);
	FCS->SetDspCmd(U.Spoilers);
	FCS->SetThrottleCmd(0,U.Throttle);
	
	FCS->SetLBrake(U.LGearBrk);
	FCS->SetRBrake(U.RGearBrk);
	FCS->SetGearCmd(U.RetrctGear);//1-放下起落架
	FCS->SetDsCmd(U.Ftaxi);//   前轮转向        //[-1,1]   

	FCS->Run(false);
}

/*
*********************************************************************************************
函数名称：JSB_GetModelOutput
函数功能：输出飞机此时状态信息
输入参数： ModelOutput结构体
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_GetModelOutput(ModelOutput *Y)
{
	/***************************************  基本状态参数  *****************************************/
	Y->V_east  =  Propagate->GetVel(FGJSBBase::eEast)*FT_TO_M;		//获取速度为英制，*FT_TO_M,转换为m/s
	Y->V_north =  Propagate->GetVel(FGJSBBase::eNorth)*FT_TO_M;     //地理系 速度
	Y->V_up    = -Propagate->GetVel(FGJSBBase ::eDown)*FT_TO_M;
	 
	Y->Vx_body =   Propagate->GetUVW(FGJSBBase::eX)*FT_TO_M;     //机体系  速度    得到苏系
	Y->Vy_body =  -Propagate->GetUVW(FGJSBBase::eZ)*FT_TO_M;
	Y->Vz_body =   Propagate->GetUVW(FGJSBBase::eY)*FT_TO_M;

	       
	Y->Psi_euler  = Propagate->GetEulerDeg(FGJSBBase::ePsi);  //苏联系欧拉角
	Y->Theta_euler= Propagate->GetEulerDeg(FGJSBBase::eTht);
	Y->Gama_euler = Propagate->GetEulerDeg(FGJSBBase::ePhi);
	if(Y->Psi_euler>=359.999) Y->Psi_euler = 0;

	Y->Wx_body =  Propagate->GetPQR(FGJSBBase::eP)*RAD_TO_DEG; //P roll //Q pitch //R yaw//苏系Wx--  P
	Y->Wy_body = -Propagate->GetPQR(FGJSBBase::eR)*RAD_TO_DEG;							//Wy--     -R
	Y->Wz_body =  Propagate->GetPQR(FGJSBBase::eQ)*RAD_TO_DEG;							//Wz--    Q

	Y->Latitude = Propagate->GetLatitudeDeg();//
	Y->Longitude= Propagate->GetLongitudeDeg();
	Y->Altitude = Propagate->GetAltitudeASL()*FT_TO_M;
	
	Y->Ax_body =  Accelerations->GetUVWdot(FGJSBBase::eX)*FT_TO_M;				
	Y->Ay_body = -Accelerations->GetUVWdot(FGJSBBase::eZ)*FT_TO_M;
	Y->Az_body =  Accelerations->GetUVWdot(FGJSBBase::eY)*FT_TO_M;////机体轴线加速度 

	Y->Alpha_deg = Auxiliary->Getalpha(FGJSBBase::inDegrees);
	Y->Beta_deg  = Auxiliary->Getbeta(FGJSBBase::inDegrees);
	Y->Psi_track = Auxiliary->GetGroundTrack()*RAD_TO_DEG;	

	Y->Vt = Auxiliary->GetVt()*FT_TO_M;	//真空速     yzq24 未经毕托管转换的值
	Y->Vd = Auxiliary->GetVground()*FT_TO_M;	//地速
	Y->Vi = Auxiliary->GetVequivalentFPS()*FT_TO_M;//等效空速  安装误差和仪表误差以及特定高度上绝热的可压缩流修正后的空速指示器读数。

	Y->Mach_number = Auxiliary->GetMach();	
	Y->Qbar = Auxiliary->Getqbar()*47.88025823;
	Y->Alt_ground = Propagate->GetDistanceAGLKm()*1000;
}

/*
*********************************************************************************************
函数名称：JSB_GetModelDerivative
函数功能：输出飞机此时状态导数信息
输入参数： ModelDerivative结构体
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_GetModelDerivative(ModelDerivative *D)
{
	D->V_dot_east	=	(Propagate->GetTb2l()*Accelerations->GetUVWdot())(2)*FT_TO_M;    //    
	D->V_dot_north	=	(Propagate->GetTb2l()*Accelerations->GetUVWdot())(1)*FT_TO_M; ;
	D->V_dot_up	=   -(Propagate->GetTb2l()*Accelerations->GetUVWdot())(3)*FT_TO_M; ;/*[地理系三轴加速度][m/s^2]*/

	D->Lat_dot_centre = (Propagate->GetVel(2)/(cos(Propagate->GetLatitude())*Propagate->GetRadius()))*RAD_TO_DEG;	/*[地心系纬度变化率][deg/s]*/
	D->Lon_dot_centre = (Propagate->GetVel(1)/(Propagate->GetRadius()))*RAD_TO_DEG;									/*[地心系经度变化率][deg/s]*/
	D->Alt_dot_centre =	 Propagate->Gethdot() * FT_TO_M;				/*[地心系高度变化率][m/s]*/

	D->Vt_dot = ((Propagate->GetUVW(1)*Accelerations->GetUVWdot(1) + Propagate->GetUVW(2)*Accelerations->GetUVWdot(2) + Propagate->GetUVW(3)*Accelerations->GetUVWdot(3))/  Auxiliary->GetVt())*FT_TO_M;
	D->Alpha_dot = Auxiliary->Getadot(FGJSBBase::inDegrees);
	D->Beta_dot  = Auxiliary->Getbdot(FGJSBBase::inDegrees);	//迎角变化率，侧滑角变化率

	D->Theta_dot =  Auxiliary->GetEulerRates(2)*RAD_TO_DEG;/*[俯仰角变化率][deg/s]*/
	D->Gama_dot  =  Auxiliary->GetEulerRates(1)*RAD_TO_DEG;/*[滚转角变化率][deg/s]*/
	D->Psi_dot   =  Auxiliary->GetEulerRates(3)*RAD_TO_DEG;/*[真航向变化率][deg/s]*/
	
	D->Wx_dot_body =  Accelerations->GetPQRdot(FGJSBBase::eP)*RAD_TO_DEG;				/*[机体X轴角速度变化率][deg/s^2]*/			
	D->Wy_dot_body = -Accelerations->GetPQRdot(FGJSBBase::eR)*RAD_TO_DEG;				/*[机体Y轴角速度变化率][deg/s^2]*/ 
	D->Wz_dot_body =  Accelerations->GetPQRdot(FGJSBBase::eQ)*RAD_TO_DEG;	
}

/*
*********************************************************************************************
函数名称：JSB_GetModelGearState
函数功能：输出飞机此时起落架状态信息
输入参数： ModelGearState结构体
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_GetModelAircraftGearState(AircraftModelGearState *G)
{
	double GearData[20];
	FGColumnVector3 force;

	force=GroundReactions->vForcesGear1;
	 G->ContactForceF[0] = force(3)/N_TO_LBS;
	 G->ContactForceF[1] = force(2)/N_TO_LBS;
	 G->ContactForceF[2] = force(1)/N_TO_LBS;

	 force=GroundReactions->vForcesGear2;
	 G->ContactForceL[0] = force(3)/N_TO_LBS;
	 G->ContactForceL[1] = force(2)/N_TO_LBS;
	 G->ContactForceL[2] = force(1)/N_TO_LBS;

	 force=GroundReactions->vForcesGear3;
	 G->ContactForceR[0] = force(3)/N_TO_LBS;
	 G->ContactForceR[1] = force(2)/N_TO_LBS;
	 G->ContactForceR[2] = force(1)/N_TO_LBS;

	 G->TouchingFlag = GroundReactions->TouchingFlag;	
	 G->DamageState=GroundReactions->DamageState;
	 G->GearStateF = FCS->GetGearPos();

	for(int idx=0;idx<3;idx++)
	{
		GroundReactions->GetLGearData(idx,GearData);//

		if(GearData[0]>0)
			G->TouchFlag[idx] = 1;			/*[三个起落架触地标志][1-触地]*//*顺序与配置文件相同，0-前起；1-左起；2-右起*/
		else
			G->TouchFlag[idx] = 0;

		G->CompressLength[idx] = GearData[1]*FT_TO_M;				/*[压缩长度][m]*/		//未做坐标系变换
		G->CompVelocity[idx] = GearData[2]*FT_TO_M;				/*[压缩速度][m/s]*/
		G->CompForce[idx] = GearData[3] / N_TO_LBS;				/*[压缩力][N]*/	

		if(idx == 0)
		{	
			G->LocationF[0] =   GearData[13]*FT_TO_M;     /*[前起落架在机体系下位置][m][苏联机体系]*/
			G->LocationF[1] =  -GearData[15]*FT_TO_M;
			G->LocationF[2] =   GearData[14]*FT_TO_M;
		}
		if(idx == 1)
		{	
			G->LocationL[0] =   GearData[13]*FT_TO_M;      /*[左起落架在机体系下位置][m][苏联机体系]*/
			G->LocationL[1] =  -GearData[15]*FT_TO_M;
			G->LocationL[2] =   GearData[14]*FT_TO_M;
		}
		if(idx == 2)
		{	
			G->LocationR[0] =   GearData[13]*FT_TO_M;     /*[右起落架在机体系下位置][m][苏联机体系]*/
			G->LocationR[1] =  -GearData[15]*FT_TO_M;
			G->LocationR[2] =   GearData[14]*FT_TO_M;
		}
	}

	if(G->TouchFlag[0] == 1)
		G->GearDirectionF  = - GroundReactions->GetSteerDeg();
	 else
		G->GearDirectionF  = 0;//未触地时输出1.0。应该输出0
}

/*
*********************************************************************************************
函数名称：JSB_GetModelOtherState
函数功能：输出飞机此时其它状态信息
输入参数： ModelOtherState结构体
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_GetModelOtherState(ModelOtherState *Other)
{
	Other->Gama_vert = (Propagate->GetEulerDeg(FGJSBBase::eTht)) - (Auxiliary->Getalpha(FGJSBBase::inDegrees));			/*[航迹倾斜角][deg]*/
	Other->SoundSpeed = (Auxiliary->in.SoundSpeed) * FT_TO_M;
	Other->TotalPressure = Auxiliary->GetTotalPressure() * Psf_TO_Pa;

	Other->Temperature = (Auxiliary->in.Temperature) /1.8 - 273.15  ;// Rankine  兰氏温度 到 摄氏度
	Other->TotalTemperature = (Auxiliary->GetTotalTemperature()) /1.8 - 273.15  ;//兰氏温度=（摄氏度+273.15）× 1.8
	Other->Density = Auxiliary->in.Density*515.3787147;//

	Other->GAceel = Accelerations->GetGravAccelMagnitude() * FT_TO_M;//
	Other->Alt_Terrain = fgic->GetTerrainElevationFtIC();

	Other->Forces_Aero[0] =  Aircraft->in.addForce(1) / N_TO_LBS;//
	Other->Forces_Aero[1] = -Aircraft->in.addForce(3) / N_TO_LBS;
	Other->Forces_Aero[2] =  Aircraft->in.addForce(2) / N_TO_LBS;

	Other->Moments_Aero[0] =  Aircraft->in.addMoment(1) / NM_TO_LBSFT;
	Other->Moments_Aero[1] = -Aircraft->in.addMoment(3) / NM_TO_LBSFT;
	Other->Moments_Aero[2] =  Aircraft->in.addMoment(2) / NM_TO_LBSFT;

	Other->Forces_Total[0] =  Aircraft->GetForces(1) / N_TO_LBS;//
	Other->Forces_Total[1] = -Aircraft->GetForces(3) / N_TO_LBS;
	Other->Forces_Total[2] =  Aircraft->GetForces(2) / N_TO_LBS;

	Other->Moments_Total[0] =  Aircraft->GetMoments(1) / NM_TO_LBSFT;
	Other->Moments_Total[1] = -Aircraft->GetMoments(3) / NM_TO_LBSFT;
	Other->Moments_Total[2] =  Aircraft->GetMoments(2) / NM_TO_LBSFT;

	Other->Nx_body =  Auxiliary->GetNcg(1);// 外力/重力
	Other->Ny_body = -Auxiliary->GetNcg(3);//  法向过载
	Other->Nz_body =  Auxiliary->GetNcg(2);
	Other->Nlf	   =  Auxiliary->GetNlf();	
}
/***************************************************  力和力矩接口函数  ***********************************************************/

/*
*********************************************************************************************
函数名称：JSB_SetAeroForcesMoment
函数功能：加入发动机推力和力矩
输入参数：苏联机体系三轴力和力矩
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_SetForcesAndMoment(double Total_FM[],int Flag)
{
	Aircraft->in.addForce(1) =  Total_FM[0] * N_TO_LBS;		//阻力+推力 苏联系转到欧美系
	Aircraft->in.addForce(3) =  -Total_FM[1] * N_TO_LBS;		//升力
	Aircraft->in.addForce(2) =  Total_FM[2] * N_TO_LBS;		//侧力
	
	if(Flag == 1)
		Aircraft->in.addForce = Aircraft->in.Tw2b * Aircraft->in.addForce;//坐标系变换 气流系到机体系

	Aircraft->in.addMoment(1) =  Total_FM[3] *0.737532809;		//滚转
	Aircraft->in.addMoment(2) =  Total_FM[5] *0.737532809;		//俯仰
	Aircraft->in.addMoment(3) = -Total_FM[4] *0.737532809;		//偏航
}

/*
*********************************************************************************************
函数名称：JSB_SetAeroDynamicData
函数功能：设置模型气动数据输入
输入参数：AeroFunction函数指针
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_SetAeroDynamicData(void (*AeroFunction)(double [],double [],double [],double [],int *flag))
{
	AeroDynamicCompute = AeroFunction;
}

/*
*********************************************************************************************
函数名称：JSB_AeroUpdate
函数功能：气动数据更新函数，被FGAircraft类中函数指针调用，将气动和推力的合力合力矩加入模型
输入参数：无
返回参数：无
备    注：调用函数指针，指向气动数据静态库计算函数！
*********************************************************************************************
*/ 
JSB_API void JSB_AeroUpdate(void)
{
	//获取当前状态量
	ModelState[0]	= Runway[2];
    ModelState[1]	= Auxiliary->Getadot(FGJSBBase::inDegrees)/RAD_TO_DEG;
    ModelState[2]	= Auxiliary->Getbdot(FGJSBBase::inDegrees)/RAD_TO_DEG;
    ModelState[3]	= Propagate->GetPQR(FGJSBBase::eP);
    ModelState[4]	= -Propagate->GetPQR(FGJSBBase::eR);
    ModelState[5]	= Propagate->GetPQR(FGJSBBase::eQ);                                                           
    ModelState[6]	= Auxiliary->GetVt()*FT_TO_M;							
    ModelState[7]	= Propagate->GetAltitudeASL()*FT_TO_M;
    ModelState[8]	= Auxiliary->Getalpha(FGJSBBase::inDegrees);
    ModelState[9]	= Auxiliary->Getbeta(FGJSBBase::inDegrees); 
	ModelState[10]	= Auxiliary->GetMach();
	ModelState[11]	= Auxiliary->Getqbar()*Psf_TO_Pa;//47.88025823;
	ModelState[12]  = MassBalance->GetMass()*14.5939;
	ModelState[14]  = FDMExec->GetDeltaT();

	//获取当前控制输入量
	ControlInput[9]  = FCS->GetThrottleCmd(0);//油门开度
	ControlInput[0]  = FCS->GetDeCmd()+FCS->GetPitchTrimCmd();		//左升降舵
	ControlInput[2]  = FCS->GetDaCmd();		//左副翼		
	ControlInput[6]  = FCS->GetDrCmd();		//方向舵
	ControlInput[4]  = FCS->GetDfCmd();		//左襟翼
	ControlInput[7]  = FCS->GetDsbCmd();		//SpeedBrake
	ControlInput[8]  = FCS->GetDspCmd();		//Spoilers
	ControlInput[12] = FCS->GetGearCmd();	//起落架收放，0-up，1-down

	if(AeroDynamicCompute!=NULL)
	{
		(*AeroDynamicCompute)(ControlInput,ModelState,Uncertain,FMAeroData,&AeroFlag);
		JSB_SetForcesAndMoment(FMAeroData,AeroFlag);
	}
} 

/***************************************************** 起落架相关 **********************************************************/
/*
*********************************************************************************************
函数名称：JSB_IsTouchingGround
函数功能：输出飞机触地标志
输入参数：无
返回参数：返回0表示未触地，返回1表示触地
*********************************************************************************************
*/
JSB_API int  JSB_IsTouchingGround()
{
	int TouchingFlag;
	TouchingFlag = GroundReactions->TouchingFlag;//自己定义   
	return TouchingFlag;
}

/*
*********************************************************************************************
函数名称：JSB_GetDamageState
函数功能：输出飞机安全状态
输入参数：无
返回参数：返回0表示安全，返回1表示受损，返回2表示坠毁
*********************************************************************************************
*/
JSB_API int  JSB_GetDamageState()
{
	int DamageState=0;
	DamageState=GroundReactions->DamageState;
	
	return DamageState;
}

/*
*********************************************************************************************
函数名称：JSB_GetForceAtContact
函数功能：输出起落架受力大小（法向力）
输入参数：idx为第idx个起落架触点，Force[3]为当前触点所受到的地面作用力，苏联系
返回参数：
*********************************************************************************************
*/
JSB_API void JSB_GetForceAtContact(int idx, double Force[3])//idx=0,1,2;
{
	FGColumnVector3 force;//使用force(1),force(2),force(3),

	switch (idx){
		case 0:force=GroundReactions->vForcesGear1;break;
		case 1:force=GroundReactions->vForcesGear2;break;
		case 2:force=GroundReactions->vForcesGear3;break;
	}
	 Force[0]=force(3)/N_TO_LBS;
	 Force[1]=force(2)/N_TO_LBS;
	 Force[2]=force(1)/N_TO_LBS;  //前轮起落架

}

/*
*********************************************************************************************
函数名称：JSB_SetRunway
函数功能：设置机场跑道信息
输入参数：Lat：跑道纬度 Lon：跑道经度 Alt：跑道海拔高度 Psi：跑道方向
返回参数：无
*********************************************************************************************
*/
JSB_API void  JSB_SetRunway (double Lat, double Lon, double Alt, double Psi)
{	
	Runway[0]  = Lat*DEG_TO_RAD;
	Runway[1]  = Lon*DEG_TO_RAD;
	Runway[2]  = Alt;
	Runway[3]  = Psi*DEG_TO_RAD;

	fgic->SetGeodLatitudeDegIC(Lat);
	fgic->SetTerrainElevationFtIC(Alt*M_TO_FT);//地形高度

}

/*
*********************************************************************************************
函数名称：JSB_GetFGearDirection
函数功能：获取前轮转向角度,前起落架类型steerable，由控制指令决定其转向角
输入参数：无
返回参数：当前前轮转向角度
*********************************************************************************************
*/
JSB_API double JSB_GetFGearDirection()
{
	double FGearDirection;
	FGearDirection=GroundReactions->GetSteerDeg();
	return -FGearDirection;
}

/*
*********************************************************************************************
函数名称：JSB_SetFirctionFactor
函数功能：设置地面模型的静摩擦系数和滚动摩擦系数，使地面滑跑过程接近真实情况
输入参数：静摩擦系数sta   和滚动摩擦系数rol
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_SetFirctionFactor(double sta,double rol)
{
	GroundReactions->SetStaticFFactor(sta);
	GroundReactions->SetRollingFFactor(rol);
}  

/*
*********************************************************************************************
函数名称：JSB_SetLGear(LGearStruct LGear)
函数功能：创建起落架并设置起落架特性参数
输入参数：起落架特性参数结构体LGear															
返回参数：无
备    注: 该函数用在设置质量参数后
*********************************************************************************************
*/
JSB_API void JSB_GreateAircraftGear(AircraftGearStruct gear)       						
{    
	GroundReactions->Create(3);
	
	double data[15] = {0};
	double Mass;

	double           Mass_cz[4]={750 , 10000 , 20000 , 30000};             //mt
	double  fspring_coeff_cz[4]={1800 , 13190 , 18600 , 52500};
	double fdamping_coeff_cz[4]={600  , 4399  , 6200  , 17500};
	double  pspring_coeff_cz[4]={5400 , 43980 , 82000 , 175000};
	double pdamping_coeff_cz[4]={1600 , 8798  , 22400 , 35000};

	Mass = MassBalance->GetMass()*14.5939;//SLUG_TO_KG
	if(Mass<200) Mass=200;

	data[0] = gear.rolling_type;

	fgLGear = GroundReactions->GetFGLGear(1);

    data[1] = gear.max_steer;				//deg

	data[2]  =  gear.LocationF[0] * M_TO_FT * 12;				//M to IN
	data[3]  = -gear.LocationF[2] * M_TO_FT * 12;
	data[4]  =  gear.LocationF[1] * M_TO_FT * 12;

	data[5]=mat_IntP1(&fspring_coeff_cz[0], Mass_cz,4,Mass);
	data[6]=mat_IntP1(&fdamping_coeff_cz[0], Mass_cz,4,Mass);
	data[7]=3;                        //中心刹车组

	(*fgLGear)->SetLGearData(data);

	fgLGear = GroundReactions->GetFGLGear(2);

	data[1] = 0;

	data[2]  =  gear.LocationL[0] * M_TO_FT * 12;				//M to IN
	data[3]  = -gear.LocationL[2] * M_TO_FT * 12;
	data[4]  =  gear.LocationL[1] * M_TO_FT * 12;

	data[5]=mat_IntP1(&pspring_coeff_cz[0], Mass_cz,4,Mass);
	data[6]=mat_IntP1(&pdamping_coeff_cz[0], Mass_cz,4,Mass);
	data[7]=1;

	(*fgLGear)->SetLGearData(data);

	fgLGear = GroundReactions->GetFGLGear(3);

	data[2]  =  gear.LocationR[0] * M_TO_FT * 12;				//M to IN
	data[3]  = -gear.LocationR[2] * M_TO_FT * 12;
	data[4]  =  gear.LocationR[1] * M_TO_FT * 12;

	data[7]=2;

	(*fgLGear)->SetLGearData(data);
}

/****************************************************   质量特性函数  ******************************************************/

/*
*********************************************************************************************
函数名称：JSB_SetMassInertia
函数功能：设置飞机质量、转动惯量、质心位置属性
输入参数：MassInertia 结构体
返回参数：无
备	  注：无
*********************************************************************************************
*/
JSB_API void  JSB_SetMassInertia(MassInertia MassIner)   
{
	double Ixx,Iyy,Izz,Ixy,Ixz,Iyz;
	FGMatrix33 BaseJ;
	FGColumnVector3 CG;

	if(MassIner.Mass_total < 0.0 || MassIner.Mass_total > 10000000) MassIner.Mass_total =0.01;

	//总质量
	MassBalance->SetEmptyWeight(MassIner.Mass_total/0.45359);//KG_TO_LBS
	ModelState[12] = MassIner.Mass_total;
	//转动惯量
	//欧美系					//苏联系
	Ixx =  MassIner.I_xx/1.35594;	//Ixx		//KG*M^2_TO_LBS*FT^2   
	Iyy =  MassIner.I_zz/1.35594;	//Izz
	Izz =  MassIner.I_yy/1.35594;	//Iyy
	 
	Ixy =  0.0;						// Ixz
	Ixz =  -MassIner.I_xy/1.35594;	// -Ixy		加上负号
	Iyz =  0.0;						// -Iyz
	
	BaseJ.InitMatrix (  Ixx , Ixy , Ixz,
						Ixy , Iyy , Iyz,
						Ixz , Iyz , Izz); 
	
	MassBalance->SetAircraftBaseInertias(BaseJ);

	if(MassIner.Xcg >10000 || MassIner.Xcg< -10000 || MassIner.Ycg > 10000 || MassIner.Ycg < -10000 || MassIner.Zcg >10000 || MassIner.Zcg <-10000 )
		MassIner.Xcg = MassIner.Ycg = MassIner.Zcg = 0.0;
	//质心位置	
	CG(1) =  MassIner.Xcg * M_TO_FT *12.0;//输入单位为英寸   in
	CG(2) = -MassIner.Zcg * M_TO_FT *12.0;
	CG(3) =  MassIner.Ycg * M_TO_FT *12.0;

	MassBalance->SetBaseCG(CG);//JSBSim结构坐标系
}

/*
*********************************************************************************************
函数名称：JSB_GetMassInertia
函数功能：获取飞机总质量、转动惯量、质心位置属性
输入参数：MassInertia 结构体
返回参数：无
备	  注：无
*********************************************************************************************
*/
JSB_API void  JSB_GetMassInertia(MassInertia *MassIner)   
{
	FGMatrix33 mj;
	//总质量
	MassIner->Mass_total = MassBalance->GetMass()*14.5939;//SLUG_TO_KG
	
	//转动惯量
	mj = MassBalance->GetJ();
	//苏联系							
	MassIner->I_xx =   mj(1,1)*1.35594; 	
	MassIner->I_zz =   mj(2,2)*1.35594;		
	MassIner->I_yy =   mj(3,3)*1.35594;		
	MassIner->I_xy =   -mj(1,3)*1.35594;	//加上负号	

	//质心位置,结构系
	MassIner->Xcg =	 MassBalance->GetXYZcg(1)*FT_TO_M /12.0; 
	MassIner->Ycg =  MassBalance->GetXYZcg(3)*FT_TO_M /12.0;
	MassIner->Zcg = -MassBalance->GetXYZcg(2)*FT_TO_M /12.0;
}

/***********************************************************  风场函数  **************************************************************/

/*
*********************************************************************************************
函数名称：JSB_SetWindVelocityInENU
函数功能：加载东北天环境下常值风
输入参数：Mag_east：常值风东向分量 Mag_north：常值风北向分量 Mag_up：常值风天向分量，单位：m/s
返回参数：无
*********************************************************************************************
*/
JSB_API void  JSB_SetWindVelocityInENU(double Mag_east, double Mag_north, double Mag_up)
{
	Winds->SetWindNED(Mag_north*M_TO_FT,Mag_east*M_TO_FT,-Mag_up*M_TO_FT);
}

/*
*********************************************************************************************
函数名称：JSB_SetWindVelocity
函数功能：设置常值风(来流，0度对应从北方吹来的风)
输入参数：Mag 水平面内风速；Psi 水平面内风向，正北指向为零度，顺时针增至360°；Mag_up 垂向风速(向下吹)为正
返回参数：无
*********************************************************************************************
*/
JSB_API void  JSB_SetWindVelocity(double Mag,double Psi,double Mag_up)
{
	Psi = Psi + 180.0;
	if(Psi>=360.0)
		Psi = Psi - 360.0;

	Winds->SetWindspeed(Mag*M_TO_FT);
	Winds->SetWindPsi(Psi*DEG_TO_RAD);
	Winds->SetWindNED(3,Mag_up*M_TO_FT);
}

/*
*********************************************************************************************
函数名称：JSB_SetTurb(int Strength)
函数功能：加载紊流风
输入参数：Strength=0:无风
				  =1:微弱
				  =2:中等
				  =3:强烈
返回参数：当前强度下的风速
*********************************************************************************************
*/
JSB_API void  JSB_SetTurbulence(int Strength)
{   	
	Winds->SetTurbType(Winds->ttMilspec);
	switch(Strength)
	 {
		  case 0:/*无风*/
	     		Winds->SetWindspeed20ft(0.0);
				Winds->SetProbabilityOfExceedence(0);
				break;   

		  case 1: /*微弱*/
				Winds->SetWindspeed20ft(25.0);
				Winds->SetProbabilityOfExceedence(3);
				break;   

		  case 2:/*中等*/
				Winds->SetWindspeed20ft(50.0);
				Winds->SetProbabilityOfExceedence(4);
				break;

		  case 3:/*强烈*/
				Winds->SetWindspeed20ft(75.0);
				Winds->SetProbabilityOfExceedence(6);
				break;
    }
}

/*
*********************************************************************************************
函数名称：JSB_SetGust(double T1,double T2,double Mag, double Psi, double Mag_up)
函数功能：设置阵风
输入参数：阵风启动时长T1,稳定时长T2，阵风水平来流大小Mag，
		  阵风水平来流方向[0-360°，沿地理系X轴为0°，顺时针增加]，阵风垂向来流大小Mag_up
返回参数：无
*********************************************************************************************
*/
JSB_API void  JSB_SetGust(double T1,double T2,double Mag, double Psi, double Mag_up)
{
	double Magnitude=0.0,x=0.0,y=0.0,z=0.0;

	Winds->GustFrame(FGWinds::gfLocal);		//NED								
	Winds->StartupGustDuration(T1);												
	Winds->SteadyGustDuration(T2);												
	Winds->EndGustDuration(T1);												

	Magnitude = sqrt(Mag * Mag + Mag_up * Mag_up); 
	Winds->GustMagnitude(Magnitude*M_TO_FT);									

	Psi = Psi + 180.0;															
	if(Psi >=360) 
		Psi = Psi - 360.0;	

	x = Mag*cos(Psi/RAD_TO_DEG)/Magnitude;									
	y = Mag*sin(Psi/RAD_TO_DEG)/Magnitude;
	z = Mag_up/ Magnitude;

	Winds->GustXComponent(x);												
	Winds->GustYComponent(y);
	Winds->GustZComponent(-z);
	
	Winds->StartGust(true);														
}

/*
*********************************************************************************************
函数名称：JSB_SetGustInBody(double T1,double T2,double Mag_X, double Mag_Y, double Mag_Z)
函数功能：设置机体系下阵风
输入参数：阵风启动时长T1,稳定时长T2，机体系X轴来流大小Mag_X，
		  机体系Y轴来流大小Mag_Y，机体系Z轴来流大小Mag_Z
返回参数：无
*********************************************************************************************
*/
JSB_API void  JSB_SetGustInBody(double T1,double T2,double Mag_X, double Mag_Y, double Mag_Z)
{
	double Magnitude=0.0;

	Winds->GustFrame(FGWinds::gfBody);										
	Winds->StartupGustDuration(T1);												
	Winds->SteadyGustDuration(T2);												
	Winds->EndGustDuration(T1);												

	Magnitude = sqrt(Mag_X* Mag_X+ Mag_Y* Mag_Y+ Mag_Z* Mag_Z); 
	Winds->GustMagnitude(Magnitude*M_TO_FT);									

	Winds->GustXComponent(Mag_X/ Magnitude);									
	Winds->GustYComponent(Mag_Z/ Magnitude);
	Winds->GustZComponent(-Mag_Y/ Magnitude);
	
	Winds->StartGust(true);														
}

/*
*********************************************************************************************
函数名称：JSB_SetGustInWind(double T1,double T2,double Mag_X, double Mag_Y, double Mag_Z)
函数功能：设置气流系下阵风
输入参数：阵风启动时长T1,稳定时长T2，气流系X轴来流大小Mag_X，
		  气流系Y轴来流大小Mag_Y，气流系Z轴来流大小Mag_Z
返回参数：无
*********************************************************************************************
*/
JSB_API void  JSB_SetGustInWind(double T1,double T2,double Mag_X, double Mag_Y, double Mag_Z)
{
	double Magnitude=0.0;

	Winds->GustFrame(FGWinds::gfWind);										
	Winds->StartupGustDuration(T1);												
	Winds->SteadyGustDuration(T2);												
	Winds->EndGustDuration(T1);												

	Magnitude = sqrt(Mag_X* Mag_X+ Mag_Y* Mag_Y+ Mag_Z* Mag_Z); 
	Winds->GustMagnitude(Magnitude*M_TO_FT);									

	Winds->GustXComponent(Mag_X/ Magnitude);									
	Winds->GustYComponent(Mag_Y/ Magnitude);
	Winds->GustZComponent(Mag_Z/ Magnitude);
	
	Winds->StartGust(true);														
}

/*
************************************************************************************************
函数名称：JSB_SetGustInENU(double T1,double T2,double Mag_east, double Mag_north, double Mag_up)
函数功能：设置东北天系下阵风
输入参数：阵风启动时长T1,稳定时长T2，阵风东向来流大小Mag_east，
		  阵风北向来流大小Mag_north，阵风天向来流大小Mag_up
返回参数：无
************************************************************************************************
*/
JSB_API void  JSB_SetGustInENU(double T1,double T2,double Mag_east, double Mag_north, double Mag_up)
{
	double Magnitude=0.0;

	Winds->GustFrame(FGWinds::gfLocal);										
	Winds->StartupGustDuration(T1);												
	Winds->SteadyGustDuration(T2);												
	Winds->EndGustDuration(T1);												

	Magnitude = sqrt(Mag_east* Mag_east+ Mag_north* Mag_north+ Mag_up* Mag_up); 
	Winds->GustMagnitude(Magnitude*M_TO_FT);									

	Winds->GustXComponent( Mag_north/ Magnitude);									
	Winds->GustYComponent( Mag_east/ Magnitude);
	Winds->GustZComponent(-Mag_up/ Magnitude);
	
	Winds->StartGust(true);														
}



/**************************************************  不确定性函数 （待完善）  *****************************************************/
/*
*********************************************************************************************
函数名称：JSB_AddAeroUncertain
函数功能：设置气动不确定性
输入参数：不确定性系数结构体
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_SetAeroUncertain(AeroUncertain Unc)
{
	Uncertain[0] = Unc.DeltaXcg;
	Uncertain[1] = Unc.DeltaYcg;
	Uncertain[2] = Unc.DeltaZcg;

	Uncertain[3] = Unc.DeltaDrag;
	Uncertain[4] = Unc.DeltaLift;
	Uncertain[5] = Unc.DeltaSide;

	Uncertain[6] = Unc.DeltaRoll;
	Uncertain[7] = Unc.DeltaYaw;
	Uncertain[8] = Unc.DeltaPitch;/*力和力矩不确定性*/

	Uncertain[9] = Unc.DeltaThrust;/*推力不确定性*/
	Uncertain[10] = Unc.DeltaDensity;
}

/***************************************************传感器执行机构相关函数***********************************************************/

/*
*********************************************************************************************
函数名称：JSB_CreateSensor(int i)
函数功能：创建传感器
输入参数：传感器的序号i
返回参数：无
备    注: 该函数用在创建飞机模型后
*********************************************************************************************
*/
JSB_API void JSB_CreateSensor(int i)        						
{    
	FCS->CreateFGSensor(i);
}

/*
*********************************************************************************************
函数名称：JSB_SetSensorAttr(int i,SensorCharaStruct SensorChara)
函数功能：设置传感器的特性参数
输入参数：传感器的序号i，传感器特性参数结构体SensorChara															
返回参数：无
备    注: 该函数用在创建传感器后
*********************************************************************************************
*/
JSB_API void JSB_SetSensorAttr(int i,SensorCharaStruct SensorChara)        						
{    
	double data[10];
	int intdata[3];
	data[0] = SensorChara.bias;
	data[1] = SensorChara.gain;
	data[2] = SensorChara.drift_rate;
	data[3] = SensorChara.lag;
	data[4] = SensorChara.min;
	data[5] = SensorChara.max;
	data[6] = SensorChara.noise_variance;
	data[7] = SensorChara.delay_time/Tick;
	data[8] = SensorChara.clipmax;
	data[9] = SensorChara.clipmin;

	intdata[0] = SensorChara.bits;
	intdata[1] = SensorChara.distribution_type;
	intdata[2] = SensorChara.noise_type;

	fgSensor = FCS->GetFGSensor(i);

	(*fgSensor)->SetSensorData(data,intdata);
}

/*
*********************************************************************************************
函数名称：JSB_SetSensorIn(int i,double input)
函数功能：设置传感器的输入
输入参数：传感器的序号i，传感器输入量input															
返回参数：无
备    注: 该函数用在创建传感器后
*********************************************************************************************
*/
JSB_API void JSB_SetSensorIn(int i,double input)        						
{    
	fgSensor = FCS->GetFGSensor(i);

	(*fgSensor)->SetSensorInput(input);
}


/*
*********************************************************************************************
函数名称：JSB_GetSensorOut(int i)
函数功能：获取传感器输出
输入参数：传感器的序号i															
返回参数：传感器i当前时刻的输出
备    注: 该函数需更新一次调用一次
*********************************************************************************************
*/
JSB_API double JSB_GetSensorOut(int i)       						
{    
	fgSensor = FCS->GetFGSensor(i);

	return (*fgSensor)->GetSensorOutput();
}


/*
*********************************************************************************************
函数名称：JSB_CreateAccelGyro(void)  
函数功能：创建角加速度陀螺
输入参数：无
返回参数：无
备    注: 该函数用在创建飞机模型后
*********************************************************************************************
*/
JSB_API void JSB_CreateAccelGyro(void)  
{   
	FCS->CreateFGGyro(0);		//苏滚转
	FCS->CreateFGGyro(1);		//苏偏航
	FCS->CreateFGGyro(2);		//苏俯仰
}

/*
*********************************************************************************************
函数名称：JSB_SetAccelGyroAttr(AccelGyroSensorStruct accelgyroSensor)  
函数功能：设置角加速度陀螺特性参数(苏联系)
输入参数：角加速度陀螺特性参数结构体accelgyroSensor															
返回参数：无
备    注: 该函数用在创建角加速度陀螺后
*********************************************************************************************
*/
JSB_API void JSB_SetAccelGyroAttr(AccelGyroSensorStruct accelgyroSensor)  
{   
	double data[10];
	int	intdata[3];
	data[0] = accelgyroSensor.gyrodWx.bias;
	data[1] = accelgyroSensor.gyrodWx.gain;
	data[2] = accelgyroSensor.gyrodWx.drift_rate;
	data[3] = accelgyroSensor.gyrodWx.lag;
	data[4] = accelgyroSensor.gyrodWx.min;
	data[5] = accelgyroSensor.gyrodWx.max;
	data[6] = accelgyroSensor.gyrodWx.noise_variance;
	data[7] = accelgyroSensor.gyrodWx.delay_time/Tick;
	data[8] = accelgyroSensor.gyrodWx.clipmax;
	data[9] = accelgyroSensor.gyrodWx.clipmin;

	intdata[0] = accelgyroSensor.gyrodWx.bits;
	intdata[1] = accelgyroSensor.gyrodWx.distribution_type;
	intdata[2] = accelgyroSensor.gyrodWx.noise_type;

	fgGyro = FCS->GetFGGyro(0);													//苏滚转
    (*fgGyro)->SetGyroAxis('x');
	(*fgGyro)->SetGyroOrientation(accelgyroSensor.Orientation);
	(*fgGyro)->SetSensorData(data,intdata);


	data[0] = accelgyroSensor.gyrodWy.bias;
	data[1] = accelgyroSensor.gyrodWy.gain;
	data[2] = accelgyroSensor.gyrodWy.drift_rate;
	data[3] = accelgyroSensor.gyrodWy.lag;
	data[4] = accelgyroSensor.gyrodWy.min;
	data[5] = accelgyroSensor.gyrodWy.max;
	data[6] = accelgyroSensor.gyrodWy.noise_variance;
	data[7] = accelgyroSensor.gyrodWy.delay_time/Tick;
	data[8] = accelgyroSensor.gyrodWy.clipmax;
	data[9] = accelgyroSensor.gyrodWy.clipmin;

	intdata[0] = accelgyroSensor.gyrodWy.bits;
	intdata[1] = accelgyroSensor.gyrodWy.distribution_type;
	intdata[2] = accelgyroSensor.gyrodWy.noise_type;

	fgGyro = FCS->GetFGGyro(1);													//苏偏航
    (*fgGyro)->SetGyroAxis('z');				
	(*fgGyro)->SetGyroOrientation(accelgyroSensor.Orientation);
	(*fgGyro)->SetSensorData(data,intdata);
	

	data[0] = accelgyroSensor.gyrodWz.bias;
	data[1] = accelgyroSensor.gyrodWz.gain;
	data[2] = accelgyroSensor.gyrodWz.drift_rate;
	data[3] = accelgyroSensor.gyrodWz.lag;
	data[4] = accelgyroSensor.gyrodWz.min;
	data[5] = accelgyroSensor.gyrodWz.max;
	data[6] = accelgyroSensor.gyrodWz.noise_variance;
	data[7] = accelgyroSensor.gyrodWz.delay_time/Tick;
	data[8] = accelgyroSensor.gyrodWz.clipmax;
	data[9] = accelgyroSensor.gyrodWz.clipmin;

	intdata[0] = accelgyroSensor.gyrodWz.bits;
	intdata[1] = accelgyroSensor.gyrodWz.distribution_type;
	intdata[2] = accelgyroSensor.gyrodWz.noise_type;

	fgGyro = FCS->GetFGGyro(2);													//苏俯仰
    (*fgGyro)->SetGyroAxis('y');
	(*fgGyro)->SetGyroOrientation(accelgyroSensor.Orientation);
	(*fgGyro)->SetSensorData(data,intdata);
}

/*
*********************************************************************************************
函数名称：JSB_GetAccelGyroOut(double * dWx,double * dWy,double * dWz)   
函数功能：获取陀螺仪输出
输入参数：陀螺仪滚转角加速率指针dWx，偏航角加速率指针dWy，俯仰角加速率指针dWz（苏联系下）														
返回参数：无
备    注: 该函数需更新一次调用一次
*********************************************************************************************
*/
JSB_API void JSB_GetAccelGyroOut(double * dWx,double * dWy,double * dWz)         							
{    
	fgGyro = FCS->GetFGGyro(0);						//苏滚转
	*dWx = (*fgGyro)->GetSensorOutput();

	fgGyro = FCS->GetFGGyro(1);						//苏偏航
	*dWy = -((*fgGyro)->GetSensorOutput());

	fgGyro = FCS->GetFGGyro(2);						//苏俯仰
	*dWz = (*fgGyro)->GetSensorOutput();	
}

/*
*********************************************************************************************
函数名称：JSB_CreateAccelerometer(void)
函数功能：创建加速度计
输入参数：无
返回参数：无
备    注: 该函数用在创建飞机模型后
*********************************************************************************************
*/
JSB_API void JSB_CreateAccelerometer(void)       						
{   
	FCS->CreateFGAccelerometer(0);			//苏滚转
	FCS->CreateFGAccelerometer(1);			//苏偏航
	FCS->CreateFGAccelerometer(2);			//苏俯仰
}

/*
*********************************************************************************************
函数名称：JSB_SetAccelerometerAttr(AccelerSensorStruct accelerSensor)
函数功能：设置加速度计特性参数
输入参数：加速度计特性参数结构体accelerSensor														
返回参数：无
备    注: 该函数用在创建加速度计后
*********************************************************************************************
*/
JSB_API void JSB_SetAccelerometerAttr(AccelerSensorStruct accelerSensor)       						
{   
	double data[10];
	int	intdata[3];
	data[0] = accelerSensor.accelerAx.bias;
	data[1] = accelerSensor.accelerAx.gain;
	data[2] = accelerSensor.accelerAx.drift_rate;
	data[3] = accelerSensor.accelerAx.lag;
	data[4] = accelerSensor.accelerAx.min;
	data[5] = accelerSensor.accelerAx.max;
	data[6] = accelerSensor.accelerAx.noise_variance;
	data[7] = accelerSensor.accelerAx.delay_time/Tick;
	data[8] = accelerSensor.accelerAx.clipmax;
	data[9] = accelerSensor.accelerAx.clipmin;

	intdata[0] = accelerSensor.accelerAx.bits;
	intdata[1] = accelerSensor.accelerAx.distribution_type;
	intdata[2] = accelerSensor.accelerAx.noise_type;

	fgAccelerometer = FCS->GetFGAccelerometer(0);
    (*fgAccelerometer)->SetAccelerometerAxis('x');
	(*fgAccelerometer)->SetAccelerometerOrientation(accelerSensor.Orientation);
	(*fgAccelerometer)->SetAccelerometerLocation(accelerSensor.Location);
	(*fgAccelerometer)->SetSensorData(data,intdata);


	data[0] = accelerSensor.accelerAy.bias;
	data[1] = accelerSensor.accelerAy.gain;
	data[2] = accelerSensor.accelerAy.drift_rate;
	data[3] = accelerSensor.accelerAy.lag;
	data[4] = accelerSensor.accelerAy.min;
	data[5] = accelerSensor.accelerAy.max;
	data[6] = accelerSensor.accelerAy.noise_variance;
	data[7] = accelerSensor.accelerAy.delay_time/Tick;
	data[8] = accelerSensor.accelerAy.clipmax;
	data[9] = accelerSensor.accelerAy.clipmin;

	intdata[0] = accelerSensor.accelerAy.bits;
	intdata[1] = accelerSensor.accelerAy.distribution_type;
	intdata[2] = accelerSensor.accelerAy.noise_type;

	fgAccelerometer = FCS->GetFGAccelerometer(1);
    (*fgAccelerometer)->SetAccelerometerAxis('z');
	(*fgAccelerometer)->SetAccelerometerOrientation(accelerSensor.Orientation);
	(*fgAccelerometer)->SetAccelerometerLocation(accelerSensor.Location);
	(*fgAccelerometer)->SetSensorData(data,intdata);


	data[0] = accelerSensor.accelerAz.bias;
	data[1] = accelerSensor.accelerAz.gain;
	data[2] = accelerSensor.accelerAz.drift_rate;
	data[3] = accelerSensor.accelerAz.lag;
	data[4] = accelerSensor.accelerAz.min;
	data[5] = accelerSensor.accelerAz.max;
	data[6] = accelerSensor.accelerAz.noise_variance;
	data[7] = accelerSensor.accelerAz.delay_time/Tick;
	data[8] = accelerSensor.accelerAz.clipmax;
	data[9] = accelerSensor.accelerAz.clipmin;

	intdata[0] = accelerSensor.accelerAz.bits;
	intdata[1] = accelerSensor.accelerAz.distribution_type;
	intdata[2] = accelerSensor.accelerAz.noise_type;

	fgAccelerometer = FCS->GetFGAccelerometer(2);
    (*fgAccelerometer)->SetAccelerometerAxis('y');
	(*fgAccelerometer)->SetAccelerometerOrientation(accelerSensor.Orientation);
	(*fgAccelerometer)->SetAccelerometerLocation(accelerSensor.Location);
	(*fgAccelerometer)->SetSensorData(data,intdata);
}

/*
*********************************************************************************************
函数名称：JSB_GetAccelerometerOut(double * Ax,double * Ay,double *Az)
函数功能：获取加速度计输出
输入参数：沿X轴的加速度指针，沿Y轴的加速度指针，沿Z轴的加速度指针（苏联系下）														
返回参数：无
备    注: 该函数需更新一次调用一次
*********************************************************************************************
*/
JSB_API void JSB_GetAccelerometerOut(double * Ax,double * Ay,double *Az)       							
{    
	fgAccelerometer = FCS->GetFGAccelerometer(0);
	*Ax = (*fgAccelerometer)->GetSensorOutput();

	fgAccelerometer = FCS->GetFGAccelerometer(1);
	*Ay = -((*fgAccelerometer)->GetSensorOutput());

	fgAccelerometer = FCS->GetFGAccelerometer(2);
	*Az = (*fgAccelerometer)->GetSensorOutput();	
}

/*
*********************************************************************************************
函数名称：JSB_CreateMagnetometer(void)
函数功能：创建磁力计
输入参数：无
返回参数：无
备    注: 该函数用在创建飞机模型后
*********************************************************************************************
*/
JSB_API void JSB_CreateMagnetometer(void)       						
{   
	FCS->CreateFGMagnetometer(0);
	FCS->CreateFGMagnetometer(1);
	FCS->CreateFGMagnetometer(2);	
}

/*
*********************************************************************************************
函数名称：JSB_SetMagnetometerAttr(MagSensorStruct magSensor)
函数功能：设置磁力计特性参数
输入参数：磁力计特性参数结构体magSensor															
返回参数：无
备    注: 该函数用在创建磁力计后
*********************************************************************************************
*/
JSB_API void JSB_SetMagnetometerAttr(MagSensorStruct magSensor)       						
{   
	double data[10];
	int intdata[3];

	data[0] = magSensor.magMx.bias;
	data[1] = magSensor.magMx.gain;
	data[2] = magSensor.magMx.drift_rate;
	data[3] = magSensor.magMx.lag;
	data[4] = magSensor.magMx.min;
	data[5] = magSensor.magMx.max;
	data[6] = magSensor.magMx.noise_variance;
	data[7] = magSensor.magMx.delay_time/Tick;
	data[8] = magSensor.magMx.clipmax;
	data[9] = magSensor.magMx.clipmin;

	intdata[0] = magSensor.magMx.bits;
	intdata[1] = magSensor.magMx.distribution_type;
	intdata[2] = magSensor.magMx.noise_type;

	fgMagnetometer = FCS->GetFGMagnetometer(0);
    (*fgMagnetometer)->SetMagnetometerAxis('x');
	(*fgMagnetometer)->SetMagnetometerOrientation(magSensor.Orientation);
	(*fgMagnetometer)->SetMagnetometerLocation(magSensor.Location);
	(*fgMagnetometer)->SetSensorData(data,intdata);


	data[0] = magSensor.magMy.bias;
	data[1] = magSensor.magMy.gain;
	data[2] = magSensor.magMy.drift_rate;
	data[3] = magSensor.magMy.lag;
	data[4] = magSensor.magMy.min;
	data[5] = magSensor.magMy.max;
	data[6] = magSensor.magMy.noise_variance;
	data[7] = magSensor.magMy.delay_time/Tick;
	data[8] = magSensor.magMy.clipmax;
	data[9] = magSensor.magMy.clipmin;

	intdata[0] = magSensor.magMy.bits;
	intdata[1] = magSensor.magMy.distribution_type;
	intdata[2] = magSensor.magMy.noise_type;

	fgMagnetometer = FCS->GetFGMagnetometer(1);
    (*fgMagnetometer)->SetMagnetometerAxis('z');
	(*fgMagnetometer)->SetMagnetometerOrientation(magSensor.Orientation);
	(*fgMagnetometer)->SetMagnetometerLocation(magSensor.Location);
	(*fgMagnetometer)->SetSensorData(data,intdata);


	data[0] = magSensor.magMz.bias;
	data[1] = magSensor.magMz.gain;
	data[2] = magSensor.magMz.drift_rate;
	data[3] = magSensor.magMz.lag;
	data[4] = magSensor.magMz.min;
	data[5] = magSensor.magMz.max;
	data[6] = magSensor.magMz.noise_variance;
	data[7] = magSensor.magMz.delay_time/Tick;
	data[8] = magSensor.magMz.clipmax;
	data[9] = magSensor.magMz.clipmin;

	intdata[0] = magSensor.magMz.bits;
	intdata[1] = magSensor.magMz.distribution_type;
	intdata[2] = magSensor.magMz.noise_type;

	fgMagnetometer = FCS->GetFGMagnetometer(2);
    (*fgMagnetometer)->SetMagnetometerAxis('y');
	(*fgMagnetometer)->SetMagnetometerOrientation(magSensor.Orientation);
	(*fgMagnetometer)->SetMagnetometerLocation(magSensor.Location);
	(*fgMagnetometer)->SetSensorData(data,intdata);
}

/*
*********************************************************************************************
函数名称：JSB_GetMagnetometerOut(double *Psi,double *magvar) 
函数功能：获取磁力计输出
输入参数：磁力计所测真航向指针Psi，当地磁差指针magvar														
返回参数：无
备    注: 该函数需更新一次调用一次
*********************************************************************************************
*/
JSB_API void JSB_GetMagnetometerOut(double *Psi,double *magvar)       							
{    
	 double Mx=0,My=0,Mz=0;//磁感应强度
	 double Theta,Gama;
	 double stet,ctet,sgam,cgam;
	 double Xh,Yh;

	fgMagnetometer = FCS->GetFGMagnetometer(0);
	Mx = (*fgMagnetometer)->GetSensorOutput();

	fgMagnetometer = FCS->GetFGMagnetometer(1);
	My = -((*fgMagnetometer)->GetSensorOutput());

	fgMagnetometer = FCS->GetFGMagnetometer(2);
	Mz = (*fgMagnetometer)->GetSensorOutput();	

	Theta = Propagate->GetEulerDeg(FGJSBBase::eTht);
	Gama  = Propagate->GetEulerDeg(FGJSBBase::ePhi);
	
	stet = sin(Theta*DEG_TO_RAD);	ctet = cos(Theta*DEG_TO_RAD);
	sgam = sin(Gama*DEG_TO_RAD);	cgam = cos(Gama*DEG_TO_RAD);
	
	Xh = Mx*ctet + Mz*sgam*stet - My*cgam*stet;	//地平坐标系下水平分量Xh
	Yh = Mz*cgam - My*sgam;						//地平坐标系下水平分量Yh

	*magvar = (*fgMagnetometer)->GetMagVariation() * RAD_TO_DEG;

	*Psi = atan2(-Yh,Xh) * RAD_TO_DEG + *magvar;

	if(*Psi<0)
		*Psi = *Psi + 360.0;
}

/*
*********************************************************************************************
函数名称：JSB_CreateActuator(int i)
函数功能：创建执行机构
输入参数：执行机构的序号i															
返回参数：无
备    注: 该函数用在创建飞机模型后
*********************************************************************************************
*/
JSB_API void JSB_CreateActuator(int i)       						
{    
	FCS->CreateFGActuator(i);
}

/*
*********************************************************************************************
函数名称：JSB_SetActuatorAttr(int i,ActuatorCharaStruct ActuatorChara)        
函数功能：设置执行机构特性参数
输入参数：执行机构的序号i，执行机构特性参数结构体ActuatorChara		
返回参数：无
备    注: 该函数用在创建飞机模型后
*********************************************************************************************
*/
JSB_API void JSB_SetActuatorAttr(int i,ActuatorCharaStruct ActuatorChara)        							
{    
	double data[6];
	data[0] = ActuatorChara.bandwidth;
	data[1] = ActuatorChara.deadband_width;
	data[2] = ActuatorChara.delay_time/Tick;
	data[3] = ActuatorChara.rate_limit;
	data[4] = ActuatorChara.position_min;
	data[5] = ActuatorChara.position_max;

	 fgActuator = FCS->GetFGActuator(i);

	(*fgActuator)->SetActuatorData(data);
}

/*
*********************************************************************************************
函数名称：JSB_SetActuatorIn(int i,double input)
函数功能：设置执行机构输入
输入参数：执行机构的序号i，输入input															
返回参数：无
备    注: 该函数需周期性调用
*********************************************************************************************
*/
JSB_API void JSB_SetActuatorIn(int i,double input)
{
	fgActuator = FCS->GetFGActuator(i);

	(*fgActuator)->SetActuatorInput(input);
}

/*
*********************************************************************************************
函数名称：JSB_GetActuatorOut(int i)
函数功能：获取执行机构输出
输入参数：执行机构的序号i															
返回参数：执行机构i当前时刻的输出
备    注: 该函数需更新一次调用一次
*********************************************************************************************
*/
JSB_API double JSB_GetActuatorOut(int i)        							
{    
	fgActuator = FCS->GetFGActuator(i);

	return (*fgActuator)->GetActuatorOutput();
}

/******************************************************  配平线性化函数  *******************************************************/

/*
*********************************************************************************************
函数名称：JSB_AirplaneTrim
函数功能：配平函数
输入参数：配平高度，天向速度，北向速度，精度因子
返回参数：无
*********************************************************************************************
*/
JSB_API void JSB_AirplaneTrim(double H,double Vup,double Vnorth,double errorThreshold)
{                                                                                   
		fgic->SetVNorthFpsIC(Vnorth*M_TO_FT);
		fgic->SetAltitudeASLFtIC(H*M_TO_FT);//海拔高度
		fgic->SetClimbRateFpsIC(Vup*M_TO_FT);

		FGTrim *fgtrim;
		
		fgtrim = new FGTrim(FDMExec,tFull);
		fgtrim->SetDebug(2);//打印基本配平过程，0可以不打印信息
		fgtrim->SetTolerance(errorThreshold);//设置配平精度  

		if ( !fgtrim->DoTrim() ) {
			fgtrim->Report();
			fgtrim->TrimStats();
		 } 
		delete fgtrim;

		SG_LOG( SG_FLIGHT, SG_INFO, "  Trim complete" );	//输出配平完成！	
}

/*
*********************************************************************************************
函数名称：JSB_GetPilotInputData
函数功能：获取当前输入控制量
输入参数：ModelInput结构体，用于存放输入值
返回参数：无
*********************************************************************************************
*/ 
JSB_API void  JSB_GetPilotInputData(ModelInput *TrimInput)
{
	
	TrimInput->Left_Elevator	 =  FCS->GetDeCmd()+FCS->GetPitchTrimCmd();
	TrimInput->Right_Elevator	 =  ControlInput[1];
	TrimInput->Left_Aileron	 =  FCS->GetDaCmd();
	TrimInput->Right_Aileron =   ControlInput[3];

	TrimInput->Left_Flap	 =  FCS->GetDfCmd();
	TrimInput->Right_Flap	 =   ControlInput[5];

	TrimInput->Rudder	 =  FCS->GetDrCmd();
	TrimInput->SpeedBrake	 =  FCS->GetDsbCmd();
	TrimInput->Spoilers	 =  FCS->GetDspCmd();

	TrimInput->Throttle	 =  FCS->GetThrottleCmd(0);
	TrimInput->LGearBrk	 =  FCS->GetLBrake();
	TrimInput->RGearBrk  =  FCS->GetRBrake();
	TrimInput->RetrctGear=  FCS->GetGearCmd();//0-up,1-down
	TrimInput->Ftaxi=  FCS->GetDsCmd();

}

/*
*********************************************************************************************
函数名称：JSB_GetAirplaneModelState
函数功能：获取仿真状态量
输入参数：AirplaneModelState结构体，用于存放状态值
返回参数：无
备    注： 输出为苏联系，用于验证配平线性化需注意！！！！ 现在角度和角速度改为欧美系,现在又改回来了
*********************************************************************************************
*/ 
JSB_API void   JSB_GetAirplaneModelState(AirplaneModelState *state,int flag)
{

	state->position[0] =  Propagate->GetLongitudeDeg();//单位deg				经
	state->position[1] =  Propagate->GetLatitudeDeg();//单位deg				纬
	state->position[2] =  Propagate->GetAltitudeASL()*FT_TO_M;//m			高
	
	if(flag == 0)			//固定翼
	{
		state->velocity[0]  =  Propagate->GetVel(FGJSBBase::eEast)*FT_TO_M;		//获取速度为英制，*FT_TO_M,转换为m/s
		state->velocity[1]  =  Propagate->GetVel(FGJSBBase::eNorth)*FT_TO_M;     //地理系 速度						东北天
		state->velocity[2]  =  -Propagate->GetVel(FGJSBBase ::eDown)*FT_TO_M;
	}
	else if(flag == 1)		//高超
	{
		state->velocity[0]  =  Auxiliary->GetVt()*FT_TO_M;		//获取真空速，*FT_TO_M,转换为m/s
		state->velocity[1]  =  Auxiliary->Getalpha(FGJSBBase::inDegrees);     //迎角，侧滑角
		state->velocity[2]  =  Auxiliary->Getbeta(FGJSBBase::inDegrees);
	}
	state->angularVelocityBCS[0] =   Propagate->GetPQR(FGJSBBase::eP)*RAD_TO_DEG;				//苏系Wx--  滚转
	state->angularVelocityBCS[1] =  -Propagate->GetPQR(FGJSBBase::eR)*RAD_TO_DEG;				//Wy--       偏航
	state->angularVelocityBCS[2] =   Propagate->GetPQR(FGJSBBase::eQ)*RAD_TO_DEG;				//Wz--    俯仰
	
	state->attitude[0]  = Propagate->GetEulerDeg(FGJSBBase::ePhi);//欧美系欧拉角  滚转
	state->attitude[1]  = Propagate->GetEulerDeg(FGJSBBase::ePsi);//航向
	state->attitude[2]  = Propagate->GetEulerDeg(FGJSBBase::eTht);//俯仰

	if(state->attitude[0]>=359.999)	state->attitude[0] = 0;	
	if(state->attitude[0]>=180)		state->attitude[0] = state->attitude[0]-360.000;/*滚转 ±180*/
	if(state->attitude[0]<=-180)	state->attitude[0] = state->attitude[0]+360.000;

	if(state->attitude[1]>=180)		state->attitude[1] = state->attitude[1]-360.000;
	if(state->attitude[1]<=-180)	state->attitude[1] = state->attitude[1]+360.000;/*航向 ±180*/

}

/*
*********************************************************************************************
函数名称：JSB_SetAirplaneModelState
函数功能：设置仿真状态量的值
输入参数：AirplaneModelState结构体，用于存放状态值,单位：M Deg
返回参数：无
*********************************************************************************************
*/ 
JSB_API void   JSB_SetAirplaneModelState(AirplaneModelState state,int flag)
{
	fgic->SetLongitudeDegIC(state.position[0]);	//单位		//经度
	fgic->SetLatitudeDegIC(state.position[1]);//    此处为  角度
	fgic->SetAltitudeASLFtIC(state.position[2]*M_TO_FT);//				经纬高

	if(flag == 0)	//固定翼
	{
		fgic->SetVEastFpsIC(state.velocity[0]*M_TO_FT);
		fgic->SetVNorthFpsIC(state.velocity[1]*M_TO_FT);//东北天
		fgic->SetVDownFpsIC(-state.velocity[2]*M_TO_FT);	
	}
	else if(flag == 1)		//高超
	{
		fgic->SetVtrueFpsIC(state.velocity[0]*M_TO_FT);
		fgic->SetAlphaDegIC(state.velocity[1]);
		fgic->SetBetaDegIC(state.velocity[2]);
	}
	fgic->SetPRadpsIC(state.angularVelocityBCS[0]*DEG_TO_RAD);  //P roll	滚转
	fgic->SetRRadpsIC(-state.angularVelocityBCS[1]*DEG_TO_RAD);  //R yaw	偏航
	fgic->SetQRadpsIC(state.angularVelocityBCS[2]*DEG_TO_RAD);  //Q pitch	俯仰

	fgic->SetPhiDegIC(state.attitude[0]);			//滚转角   
	fgic->SetPsiDegIC(state.attitude[1]);			//航向角   
	fgic->SetThetaDegIC(state.attitude[2]);			//俯仰角

	FDMExec->RunIC();
}

/*
*********************************************************************************************
函数名称：JSB_GetTrimModelState
函数功能：获取配平线性化状态量
输入参数：TrimModelOutput结构体，用于存放12个状态值
返回参数：无
*********************************************************************************************
*/ 
JSB_API void JSB_GetTrimModelState(TrimModelOutput *TrimData)
{
	TrimData->Vt			= Auxiliary->GetVt()*FT_TO_M;					//yzq
	TrimData->alpha_deg		= Auxiliary->Getalpha(FGJSBBase::inDegrees);
	TrimData->Theta_euler	= Propagate->GetEulerDeg(FGJSBBase::eTht);

	TrimData->Wz_body		= Propagate->GetPQR(FGJSBBase::eQ)*RAD_TO_DEG;//Q
	TrimData->beta_deg		= Auxiliary->Getbeta(FGJSBBase::inDegrees);
	TrimData->Gama_euler		= Propagate->GetEulerDeg(FGJSBBase::ePhi);

	TrimData->Wx_body		= Propagate->GetPQR(FGJSBBase::eP)*RAD_TO_DEG;//P
	TrimData->Psi_euler		= Propagate->GetEulerDeg(FGJSBBase::ePsi);
	TrimData->Wy_body		= -Propagate->GetPQR(FGJSBBase::eR)*RAD_TO_DEG;//R

	TrimData->Latitude		= Propagate->GetLatitudeDeg();
	TrimData->Longitude		= Propagate->GetLongitudeDeg();
	TrimData->Altitude		= Propagate->GetAltitudeASL()*FT_TO_M;

	TrimData->Vx_body		= Propagate->GetUVW(FGJSBBase::eX)*FT_TO_M;
	TrimData->Vy_body		= -Propagate->GetUVW(FGJSBBase::eZ)*FT_TO_M;
	TrimData->Vz_body		= Propagate->GetUVW(FGJSBBase::eY)*FT_TO_M;

	TrimData->PitchTrim		= FCS->GetPitchTrimCmd();
}

/***************************************************   JSBSim线性化方法，暂不可用******************************************************/

/*
*********************************************************************************************
函数名称：JSB_Linearization
函数功能：JSBSim内置线性化函数
输入参数：A、B、C、D二维数组
返回参数：无
备    注: 暂不可用
*********************************************************************************************
*/
JSB_API void  JSB_Linearization(double A[12][12],double B[12][4],double C[12][12],double D[12][4])
{
	double StateData[500];
	FGLinearization(FDMExec,tFull,StateData);
	int k = 0;
	for(int i=0;i<12;i++)		//bu hua     A
	{
		for(int j=0;j<12;j++)
		{
			A[i][j]=StateData[k];
			k++;		
		}
	}
	for(int i=0;i<12;i++)		//bu hua    B
	{
		for(int j=0;j<4;j++)
		{
			B[i][j]=StateData[k];	
			k++;
		}
	}
	for(int i=0;i<12;i++)		//bu hua     C
	{
		for(int j=0;j<12;j++)
		{
			C[i][j]=StateData[k];
			k++;	
		}
	}
	for(int i=0;i<12;i++)		//bu hua     D
	{
		for(int j=0;j<4;j++)
		{
			D[i][j]=StateData[k];	
			k++;
		}
	}
}

/*
*********************************************************************************************
函数名称：JSB_OutputABCD
函数功能：输出配平线性化矩阵A,B,C,D和状态量Xtrim，Ytrim，Utrim到文本中，欧美系坐标以及欧美系
输入参数：4个矩阵
返回参数：无
备    注：状态量苏联系坐标，英制单位，FT、Rad  和国际单位制，用于MATLAB验证配平线性化结果
*********************************************************************************************
*/ 
JSB_API void JSB_OutputABCD(double A[12][12],double B[12][4],double C[12][12],double D[12][4])
{
	FILE	*fpdata;
	TrimModelOutput TrimData;
	fpdata=fopen("ABCD1.txt","w");
	fprintf(fpdata," A:\n");
	for(int i=0;i<12;i++)		//bu hua    输出 A
	{
		for(int j=0;j<12;j++)
		{
			fprintf(fpdata,"%20.15f\t",A[i][j]);	
		}
		fprintf(fpdata,"\n");
	}
	fprintf(fpdata,"\n");
	
	fprintf(fpdata," B:\n");	
	
	for(int i=0;i<12;i++)		//bu hua    输出 B
	{
		for(int j=0;j<4;j++)
		{
			fprintf(fpdata,"%20.15f\t",B[i][j]);	
		}
		fprintf(fpdata,"\n");
	}
	fprintf(fpdata,"\n");

	fprintf(fpdata," C:\n");
	for(int i=0;i<12;i++)		//bu hua    输出 C
	{
		for(int j=0;j<12;j++)
		{
			fprintf(fpdata,"%20.15f\t",C[i][j]);	
		}
		fprintf(fpdata,"\n");
	}
	fprintf(fpdata,"\n");

	fprintf(fpdata," D:\n");
	for(int i=0;i<12;i++)		//bu hua    输出 D 
	{
		for(int j=0;j<4;j++)
		{
			fprintf(fpdata,"%20.15f\t",D[i][j]);	
		}
		fprintf(fpdata,"\n");
	}
	fprintf(fpdata,"\n");
	
	JSB_GetTrimModelState(&TrimData);
	fprintf(fpdata,"X/Ytrim:\n");
	fprintf(fpdata,"Vt      ft/s	m/s  :%15.8f\t%15.8f\n",TrimData.Vt*M_TO_FT,				TrimData.Vt);
	fprintf(fpdata,"Alpha   rad     deg  :%15.8f\t%15.8f\n",TrimData.alpha_deg*DEG_TO_RAD,		TrimData.alpha_deg);
	fprintf(fpdata,"Theta   rad	    deg  :%15.8f\t%15.8f\n",TrimData.Theta_euler*DEG_TO_RAD,	TrimData.Theta_euler);
	fprintf(fpdata,"Q/Wz    rad/s   deg/s:%15.8f\t%15.8f\n",TrimData.Wz_body*DEG_TO_RAD,		TrimData.Wz_body);
	fprintf(fpdata,"Beta    rad	    deg  :%15.8f\t%15.8f\n",TrimData.beta_deg*DEG_TO_RAD,		TrimData.beta_deg);
	fprintf(fpdata,"Phi     rad	    deg  :%15.8f\t%15.8f\n",TrimData.Gama_euler*DEG_TO_RAD,		TrimData.Gama_euler);
	fprintf(fpdata,"P/Wx    rad/s   deg/s:%15.8f\t%15.8f\n",TrimData.Wx_body*DEG_TO_RAD,		TrimData.Wx_body);
	fprintf(fpdata,"Psi     rad	    deg  :%15.8f\t%15.8f\n",TrimData.Psi_euler*DEG_TO_RAD,		TrimData.Psi_euler);
	fprintf(fpdata,"R/Wy    rad/s	deg/s:%15.8f\t%15.8f\n",TrimData.Wy_body*DEG_TO_RAD,		TrimData.Wy_body);
	fprintf(fpdata,"Lat     rad	    deg  :%15.8f\t%15.8f\n",TrimData.Latitude*DEG_TO_RAD,		TrimData.Latitude);
	fprintf(fpdata,"Lon     rad	    deg  :%15.8f\t%15.8f\n",TrimData.Longitude*DEG_TO_RAD,		TrimData.Longitude);
	fprintf(fpdata,"Alt     ft	    m    :%15.8f\t%15.8f\n",TrimData.Altitude*M_TO_FT,			TrimData.Altitude);


	fprintf(fpdata,"Vx      ft/s    m/s  :%15.8f\t%15.8f\n",TrimData.Vx_body*M_TO_FT,	TrimData.Vx_body);
	fprintf(fpdata,"Vy      ft/s    m/s  :%15.8f\t%15.8f\n",TrimData.Vy_body*M_TO_FT,	TrimData.Vy_body);
	fprintf(fpdata,"Vz      ft/s    m/s  :%15.8f\t%15.8f\n\n",TrimData.Vz_body*M_TO_FT,	TrimData.Vz_body);

	fprintf(fpdata,"Veast      ft/s    m/s  :%15.8f\t%15.8f\n",Propagate->GetVel(FGJSBBase::eEast),			Propagate->GetVel(FGJSBBase::eEast)*FT_TO_M);//FT
	fprintf(fpdata,"Vnorth     ft/s    m/s  :%15.8f\t%15.8f\n",Propagate->GetVel(FGJSBBase::eNorth),		Propagate->GetVel(FGJSBBase::eNorth)*FT_TO_M);
	fprintf(fpdata,"Vup        ft/s    m/s  :%15.8f\t%15.8f\n\n",-Propagate->GetVel(FGJSBBase ::eDown),		-Propagate->GetVel(FGJSBBase ::eDown)*FT_TO_M);

	fprintf(fpdata,"    配平状态:\n");
	fprintf(fpdata,"	经纬高		度、米	：%25.15f\t%25.15f\t%25.15f\n",TrimData.Longitude,		TrimData.Latitude,	TrimData.Altitude);
	fprintf(fpdata,"	东北天		米/秒	：%25.15f\t%25.15f\t%25.15f\n",Propagate->GetVel(FGJSBBase::eEast)*FT_TO_M,Propagate->GetVel(FGJSBBase::eNorth)*FT_TO_M,-Propagate->GetVel(FGJSBBase ::eDown)*FT_TO_M);
	fprintf(fpdata,"滚转俯仰偏航	度/秒	：%25.15f\t%25.15f\t%25.15f\n",TrimData.Wx_body,		TrimData.Wz_body,	TrimData.Wy_body);
	fprintf(fpdata,"滚转俯仰偏航	度		：%25.15f\t%25.15f\t%25.15f\n\n",TrimData.Gama_euler,	TrimData.Theta_euler,	TrimData.Psi_euler);

	fprintf(fpdata,"	VxVyVz		m/s	  ：%15.8f\t%15.8f\t%15.8f\n",TrimData.Vx_body,	TrimData.Vy_body,	TrimData.Vz_body);
	fprintf(fpdata,"VtAlphaBeta		m/s、度：%15.8f\t%15.8f\t%15.8f\n\n",TrimData.Vt,	TrimData.alpha_deg,	TrimData.beta_deg);

	fprintf(fpdata,"Utrim:\n");
	fprintf(fpdata,"ThtlCmd norm           :%25.15f\n",	FCS->GetThrottleCmd(0));
	fprintf(fpdata,"DaCmd   norm           :%25.15f\n",	FCS->GetDaCmd());
	fprintf(fpdata,"DeCmd   norm           :%25.15f\n",	FCS->GetDeCmd()+FCS->GetPitchTrimCmd());
	fprintf(fpdata,"DrCmd   norm	       :%25.15f\n",	FCS->GetDrCmd());
	fprintf(fpdata,"PitchTrimCmd   norm    :%25.15f\n",	FCS->GetPitchTrimCmd());

	fclose(fpdata);
}

/********************************************************* 其它函数 *********************************************************/

/*
*********************************************************************************************
函数名称：JSB_mexTest
函数功能：MATLAB的mex方法测试函数
输入参数：无
返回参数：返回110，证明CMex函数可用
*********************************************************************************************
*/ 
JSB_API double JSB_mexTest(void)
{
	return 110;
}

/*
*********************************************************************************************
函数名称：JSB_GetFixedDeltaTime
函数功能：获取当前仿真的固定步长
输入参数：无
返回参数：固定时间步长
*********************************************************************************************
*/ 
JSB_API double JSB_GetFixedDeltaTime (void)
{
	return FDMExec->GetDeltaT();;
}


void main()
{	
	FILE *fp;
	fp=fopen("data1.txt","w");
	double time = 0;

	double throttle0;
	double elevator0;
	double aileron0;
	double rudder0;
	double PitchTrim0;
	double A[12][12];double B[12][4];double C[12][12];double D[12][4];
	ModelInput U;  //输入信号
	ModelOutput Y0;		//输出量
	ModelInitialState X0;//结构体初始化，测试输入量
	AirplaneModelState X;
	MassInertia M0,M1;
	AircraftModelGearState G0;
	ModelDerivative D0;
	

	M0.Mass_total = 570.6;//570.6
	M0.I_xx = 572.38932;
	M0.I_yy = 687.49045;
	M0.I_zz = 1168.6336;
	M0.I_xy = 39.50556;
	M0.Xcg = 2.93813;//0.0;
	M0.Ycg = -0.1693;//0.0;
	M0.Zcg = 0.0;

	AirplaneModelState state;

	JSB_CreateAirplane();
	JSB_SetMassInertia(M0);

	JSB_GetMassInertia(&M1);

	JSB_SimReset();



	//JSB_CreateLGear(3);

	AircraftGearStruct gear = {0};
	//LGear.spring_coeff = 1800;
	//LGear.brake_group = 6;
	//LGear.damping_coeff = 600;
	//LGear.dynamic_friction = 0.5;

	gear.LocationF[0] = 1.715;//-2.0110;
	gear.LocationF[1] = -1.3193;//-1.0235;
	gear.LocationF[2] = 0.0;

	gear.LocationL[0] = 3.173;//0.2286;
	gear.LocationL[1] = -1.3193;//-1.07;
	gear.LocationL[2] = 1.389;//0.841;

	gear.LocationR[0] = 3.173;//0.2286;
	gear.LocationR[1] = -1.3193;//-1.07;
	gear.LocationR[2] = -1.389;//0.841;

	//LGear.Orientation[0] = 0.0;
	//LGear.Orientation[1] = 0.0;//45.0*DEG_TO_RAD;
	//LGear.Orientation[2] = 0.0;

	gear.max_steer = 5;
	//LGear.rolling_friction = 0.02;
	//LGear.static_friction = 0.8;
	JSB_GreateAircraftGear(gear);

	//LGearStruct LGear2 = {0};

	//LGear2.spring_coeff = 5400;
	//LGear2.brake_group = 1;
	//LGear2.damping_coeff = 1600;
	//LGear2.dynamic_friction = 0.5;


	//LGear2.Location[0] = 3.173;//0.2286;
	//LGear2.Location[1] = -1.3193;//-1.07;
	//LGear2.Location[2] = 1.389;//0.841;

	//LGear.Orientation[0] = 0.0;
	//LGear.Orientation[1] = 45.0*DEG_TO_RAD;
	//LGear.Orientation[2] = 0.0;

	//LGear2.max_steer = 0;
	//LGear2.rolling_friction = 0.02;
	//LGear2.static_friction = 0.8;
	//JSB_SetLGear(2,LGear2);


	//LGearStruct LGear3 = {0};

	//LGear3.spring_coeff = 5400;
	//LGear3.brake_group = 2;
	//LGear3.damping_coeff = 1600;
	//LGear3.dynamic_friction = 0.5;
	//LGear3.Location[0] = 9;
	//LGear3.Location[1] = 33.1102362;
	//LGear3.Location[2] = -42.1259843;
	
	//LGear3.Location[0] = 3.173;//0.2286;
	//LGear3.Location[1] = -1.3193;//-1.07;
	//LGear3.Location[2] = -1.389;//-0.841;

	//LGear3.Orientation[0] = 0.0;
	//LGear3.Orientation[1] = 45.0*DEG_TO_RAD;
	//LGear3.Orientation[2] = 0.0;

	//LGear3.max_steer = 0;
	//LGear3.rolling_friction = 0.02;
	//LGear3.static_friction = 0.8;
	//JSB_SetLGear(3,LGear3);


	JSB_SimReset();


	//JSB_SetAeroDynamicData(ComputeAerodynamic);
	JSB_SetRunway(0.0,0.0,500,0);
	X0.Altitude=500;//海拔高度
	X0.Latitude=0.0;
	X0.Longitude=0.0;
	X0.V_east=0.0;//	
	X0.V_north=0.0;//	
	X0.V_up=0.0;//0.00;

	X0.Wx_body=0.0;
	X0.Wy_body=0.0;		
	X0.Wz_body=0.0;

	X0.Theta_euler= 0.0;	//俯仰角
	X0.Gama_euler=0.00000000;	//滚转角
	X0.Psi_euler=0.00000000;	//偏航角
	//JSB_SetRunway(36.033960,111.488630,500,200);

	JSB_SetRunway(0.0,0.0,500,0.0);

	JSB_SetInitialState(X0);//设置初始状态量
	JSB_GetModelOutput(&Y0);

	U.Left_Aileron=0.0;
	U.Left_Elevator=0.0;
	U.Rudder=0.0;
	U.Throttle=0;
	U.Ftaxi = 0.0;
	U.LGearBrk = 0.5;
	U.RGearBrk = 0.5;

//	JSB_SetWindVelocity(1.414,180,6);				//设置常值风
	//gust(0)=-Winds->GetTotalWindNED(2)*FT_TO_M;		    //常值东风
	//gust(1)=-Winds->GetTotalWindNED(1)*FT_TO_M;			//北风
	//gust(2)= Winds->GetTotalWindNED(3)*FT_TO_M;			//天向风


	//JSB_SetTurbulence(2);						//设置紊流

	//JSB_SetGustInBody(1,1,1,2,3);				//设置阵风
	//JSB_SetGustInWind(1.0,1.0,2.0,3.0,1.0);
	//JSB_SetGustInENU(1.0,1.0,1.0,3.0,2.0);
	//JSB_SetGust(1.0,1.0,sqrt(2.0),45,2.0);


	//FGColumnVector3  wind;
	//wind(0)=Winds->GetTotalWindNED(0);
	//wind(1)=Winds->GetTotalWindNED(1);
	//wind(2)=Winds->GetTotalWindNED(2);
	//
	//FGColumnVector3 gust;

	//MagSensorStruct magSensor={0};
	//magSensor.Location[0]=0.1;
	//magSensor.magMx.bias = 0.5;
	//magSensor.Orientation[0]=1.0;

	//JSB_SetMagnetometer(magSensor);			

	//double psi_mag = 0.0;


	//ActuatorCharaStruct ActuatorChara1={0};
	//ActuatorChara1.delay_time = 0.1;


	//JSB_CreateActuator(1);
	//JSB_SetActuatorAttr(1,ActuatorChara1);   

	//ActuatorCharaStruct ActuatorChara2={0};
	//ActuatorChara2.delay_time = 0.2;
	//
	//JSB_CreateActuator(2);
	//JSB_SetActuatorAttr(2,ActuatorChara2);   


	//double actuator1=0.0, actuator2=0.0;

	//double input=0.0,output=0.0,output2=0.0;

	//SensorCharaStruct Sensor1 = {0};
	//Sensor1.lag = 10.0;

	//JSB_CreateSensor(1);
	//JSB_SetSensorAttr(1,Sensor1);

	//SensorCharaStruct Sensor2 = {0};
	//Sensor2.lag = 20.0;

	//JSB_CreateSensor(2);
	//JSB_SetSensorAttr(2,Sensor2);


	//MagSensorStruct magSensor={0};
	//magSensor.magMx.bias = 1000.0;


	//JSB_CreateMagnetometer();
	//JSB_SetMagnetometerAttr( magSensor);
	//double psi_mag=0.0,psi=0.0,magvar=0.0;



	//AccelerSensorStruct accelerSensor={0};
	//accelerSensor.Orientation[1] = 1.0; 
	//accelerSensor.accelerAx.bias = 1.0;
	//accelerSensor.accelerAy.bias = 2.0;
	//accelerSensor.accelerAz.bias = 3.0;
	//
	//JSB_CreateAccelerometer();
	//JSB_SetAccelerometerAttr(accelerSensor);    
	//double Ax=0.0,Ay=0.0,Az=0.0;

	//AccelGyroSensorStruct accelgyroSensor={0};
	//accelgyroSensor.gyrodWx.bias = 1.0;
	//accelgyroSensor.gyrodWy.bias = 2.0;
	//accelgyroSensor.gyrodWz.bias = 3.0;

	//accelgyroSensor.Orientation[0]=0.0*RAD_TO_DEG;
	//accelgyroSensor.Orientation[1]=0.0*RAD_TO_DEG;
	//accelgyroSensor.Orientation[2]=0.0*RAD_TO_DEG;

	//JSB_CreateAccelGyro();
	//JSB_SetAccelGyroAttr(accelgyroSensor);

	//double dWx,dWy,dWz;
	//dWx = 0.0;
	//dWy = 0.0;
	//dWz = 0.0;
	//
	//double dWx1,dWy1,dWz1;
	//dWx1 = 0.0;
	//dWy1 = 0.0;
	//dWz1 = 0.0;
	
	//SensorCharaStruct Sensor2 = {0};
	//Sensor2.delay = 0.02;
	//JSB_SetSensor(2,Sensor2,&input);

//	double turbmag=0.0;
//	turbmag=Winds->GetTurbMagnitude();
	//Aircraft->SetWingArea(10);

//	U.RGearBrk = 0.45;
//	U.LGearBrk = 0.45;		
	
//	double input=0.0;

	double Force0[3]={0};
	double Force1[3]={0};
	double Force2[3]={0};
	
	AircraftModelGearState G={0};

	for(int i =0; i<1000;i++)
	{
		JSB_SetModelInput(U);
		time += JSB_SimUpdate(0.005);
		JSB_GetModelOutput(&Y0);
		JSB_GetModelAircraftGearState(&G0);
		JSB_GetModelDerivative(&D0);

		//actuator1 = JSB_GetActuatorOut(1);
		//actuator2 = JSB_GetActuatorOut(2);

		//output = JSB_GetSensorOut(1);
		//output2 = JSB_GetSensorOut(2);

		JSB_GetModelAircraftGearState( &G);

		JSB_GetForceAtContact( 0,Force0);  
		JSB_GetForceAtContact( 1,Force1); 
		JSB_GetForceAtContact( 2,Force2); 

		printf("t=%.3f\t 前支撑力=%.4f\t  阻力=%.4f\t  侧力=%.4f\n",time,G.ContactForceF[0],G.ContactForceF[1],G.ContactForceF[2]);
		printf("t=%.3f\t 左支撑力=%.4f\t  阻力=%.4f\t  侧力=%.4f\n",time,G.ContactForceL[0],G.ContactForceL[1],G.ContactForceL[2]);
		printf("t=%.3f\t 右支撑力=%.4f\t  阻力=%.4f\t  侧力=%.4f\n\n",time,G.ContactForceR[0],G.ContactForceR[1],G.ContactForceR[2]);

		//JSB_GetMagnetometerOut(&psi_mag,&magvar);  

		//JSB_GetAccelerometerOut(&Ax,&Ay,&Az);

		
		//JSB_GetAccelGyroOut(&dWx,&dWy,&dWz);

		//dWx1 =  Accelerations->GetPQRdot(1);
		//dWz1 =  Accelerations->GetPQRdot(2);
		//dWy1 = -Accelerations->GetPQRdot(3);

		//gust(0)=-Winds->GetTotalWindNED(2)*FT_TO_M;		    //常值东风
		//gust(1)=-Winds->GetTotalWindNED(1)*FT_TO_M;			//北风
		//gust(2)= Winds->GetTotalWindNED(3)*FT_TO_M;			//天向风

		//gust(0)=Winds->GetTotalWindNED(1)*FT_TO_M;		//body gust wind
		//gust(1)=-Winds->GetTotalWindNED(3)*FT_TO_M;
		//gust(2)=Winds->GetTotalWindNED(2)*FT_TO_M;

		//gust(0)=Winds->GetTotalWindNED(1)*FT_TO_M;			//气流系阵风
		//gust(1)=Winds->GetTotalWindNED(2)*FT_TO_M;
		//gust(2)=Winds->GetTotalWindNED(3)*FT_TO_M;

		//gust(0)=-Winds->GetTotalWindNED(2)*FT_TO_M;			//东北天系阵风
		//gust(1)=-Winds->GetTotalWindNED(1)*FT_TO_M;
		//gust(2)= Winds->GetTotalWindNED(3)*FT_TO_M;
	
		//gust(0)=Winds->GetTotalWindNED(1)*FT_TO_M;			//东北天系阵风
		//gust(1)=Winds->GetTotalWindNED(2)*FT_TO_M;
		//gust(2)=Winds->GetTotalWindNED(3)*FT_TO_M;

		//	if(i==25)
		//	JSB_SetTurbulence(0);
		//JSB_SetGust(0,0,0);
		//turbmag=Winds->GetTurbMagnitude()*FT_TO_M;
	//	printf("t=%.3f\t h=%.2f\t Vt=%.2f\t theta=%.2f\t psi=%.4f\n",time,Y0.Altitude,Y0.Vt,Y0.Theta_euler,turbmag);
		//printf("t=%.3f\t h=%.2f\t Vt=%.2f\t gust(0)=%.2f\t gust(1)=%.2f\t gust(2)=%.4f\n",time,Y0.Altitude,Y0.Vt,gust(0),gust(1),gust(2));


		//printf("t=%.3f\t input=%.4f\t  act1=%.4f\t  act2=%.4f\n",time,input,actuator1,actuator2);
//		printf("t=%.3f\t input=%.4f\t  act1=%.4f\t  act2=%.4f\n",time,input,output,output2);


		//JSB_GetMagnetometerOut(&psi_mag);  

		//printf("t=%.3f\t  mag_psi=%.4f\t  psi=%.4f\t  h=%.4f\t  Vd=%.4f\t  Vt=%.4f\t\n",time,psi_mag,Y0.Psi_euler,Y0.Altitude,Y0.Vd,Y0.Vt);

		//printf("t=%.3f\t mag_psi=%.4f\t  psi=%.4f\t  magvar=%.4f\n",time,psi_mag,Y0.Psi_euler,magvar);

		//printf("t=%.3f\t dWx=%.4f\t  dWy=%.4f\t  dWz=%.4f\t  Y0.Ax_body=%.4f\t  Y0.Ay_body=%.4f\t  Y0.Az_body=%.4f\n",time,dWx,dWy,dWz,D0.Wx_dot_body,D0.Wy_dot_body,D0.Wz_dot_body);
		//printf("t=%.3f\t Ax=%.4f\t  Ay=%.4f\t  Az=%.4f\t  Y0.Ax_body=%.4f\t  Y0.Ay_body=%.4f\t  Y0.Az_body=%.4f\n",time,Ax,Ay,Az,Y0.Ax_body,Y0.Ay_body,Y0.Az_body);


		//printf("t=%.3f\t  dWx=%.4f\t  dWx_gyro=%.4f\t   dWy=%.4f\t  dWy_gyro=%.4f\t  dWz=%.4f\t  dWz_gyro=%.4f\n",time,dWx1,dWx,dWy1,dWy,dWz1,dWz);


		fprintf(fp,"%6.3f\t",time); //1
		fprintf(fp,"%6.3f\t%6.3f\t%6.3f\t",G.ContactForceF[0],G.ContactForceF[1],G.ContactForceF[2]);
		fprintf(fp,"%6.3f\t%6.3f\t%6.3f\t",G.ContactForceL[0],G.ContactForceL[1],G.ContactForceL[2]);
		fprintf(fp,"%6.3f\t%6.3f\t%6.3f\n",G.ContactForceR[0],G.ContactForceR[1],G.ContactForceR[2]);
	}

	getchar();

//	 JSB_AirplaneTrim(784.554,0.0,52.0,1E-7);//double H,double Vup,double Vnorth,double errorThreshold（不能用10^-6，可以用1E-7或0.0000001）无用 // 784.554,0.0,52.0
//	 
//	 U.Throttle = FCS->GetThrottleCmd(0);
//	   //U.Left_Elevator = FCS->GetDeCmd();
//	   //U.Left_Aileron = FCS->GetDaCmd();
//	   U.Rudder = FCS->GetDrCmd();
//	   PitchTrim0 = FCS->GetPitchTrimCmd();
//	  JSB_GetModelOutput(&Y0);
//	  JSB_GetAirplaneModelState(&state);
//		//JSB_Linearization(A,B,C,D);
//
//    printf("TrimResult1:%.6f\t%.6f\t%.10f\t%.10f\t%.10f\n",Y0.Altitude,Y0.Vt,Y0.Theta_euler,Y0.Gama_euler,Y0.Psi_euler);
////	printf("TrimResult10:%.20f,%.20f,%.20f,%.10f,%.10f,%.10f\r\n",Y0.Wx_body,Y0.Wy_body,Y0.Wz_body,Y0.Wx_dot_body,Y0.Wy_dot_body,Y0.Wz_dot_body);
//	printf("Trim:%.6f,%.6f,%.6f,%.6f，%.6f\r\n",U.Throttle,U.Left_Elevator,U.Left_Aileron,U.Rudder,PitchTrim0);
//
//	printf("TrimResult4:%.10f,%.10f,%.10f,%.10f,%.10f,%.10f\r\n\n",state.attitude[0],state.attitude[1],state.attitude[2],state.angularVelocityBCS[0],state.angularVelocityBCS[1],state.angularVelocityBCS[2]);
//	//JSB_OutputABCD(A,B,C,D);
//	//for(int i=0;i<200;i++)
//	//JSB_SimUpdate(0.001);
//	FGMatrix33 Tb2l,Tb2l0;
//
//	Tb2l=Propagate->GetTb2l();
//	JSB_GetAirplaneModelState(&X);
//
//	//JSB_SimReset();
//	//JSB_SetAirplaneModelState(X);
//
//	//U.Aileron = U.Aileron + 0.001+0.001*0.001*abs(U.Aileron); 
//	//JSB_SetModelInput(U);
//
//	JSB_GetModelOutput(&Y0);
//	JSB_GetAirplaneModelState(&state);
//
//	U.Throttle = FCS->GetThrottleCmd(0);
//	U.Left_Elevator = FCS->GetDeCmd();
//	U.Left_Aileron = FCS->GetDaCmd();
//	U.Rudder = FCS->GetDrCmd();
//	PitchTrim0 = FCS->GetPitchTrimCmd();
//
//	JSB_GetPilotInputData(&U);
//	printf("Reset  :%.6f\t%.6f\t%.10f\t%.10f\t%.10f\n",Y0.Altitude,Y0.Vt,Y0.Theta_euler,Y0.Gama_euler,Y0.Psi_euler);
////	printf("TrimResult10:%.20f,%.20f,%.20f,%.10f,%.10f,%.10f\r\n",Y0.Wx_body,Y0.Wy_body,Y0.Wz_body,Y0.Wx_dot_body,Y0.Wy_dot_body,Y0.Wz_dot_body);
//	printf("Trim:%.6f,%.6f,%.6f,%.6f，%.6f\r\n",U.Throttle,U.Left_Elevator,U.Left_Aileron,U.Rudder,PitchTrim0);
//
//	//printf("Reset:  %.10f,%.10f,%.10f,%.10f,%.10f,%.10f\r\n\n",state.attitudeHPR[0],state.attitudeHPR[1],state.attitudeHPR[2],state.angularVelocityBCS[0],state.angularVelocityBCS[1],state.angularVelocityBCS[2]);
//
//
//	//U.Aileron = U.Aileron + 0.1;//0.001+0.001*0.001*abs(U.Aileron); 
//	JSB_SetModelInput(U);
//
//	JSB_SimUpdate(0.005);
//
//	JSB_GetModelOutput(&Y0);
//	JSB_GetAirplaneModelState(&state);
//	U.Throttle = FCS->GetThrottleCmd(0);
//	U.Left_Elevator = FCS->GetDeCmd();
//	U.Aileron = FCS->GetDaCmd();
//	U.Rudder = FCS->GetDrCmd();
//	PitchTrim0 = FCS->GetPitchTrimCmd();
//	JSB_GetPilotInputData(&U);
//
//    printf("Reset  :%.6f\t%.6f\t%.10f\t%.10f\t%.10f\n",Y0.Altitude,Y0.Vt,Y0.Theta_euler,Y0.Gama_euler,Y0.Psi_euler);
// 	printf("TrimResult10:%.20f,%.20f,%.20f,%.10f,%.10f,%.10f\r\n",Y0.Wx_body,Y0.Wy_body,Y0.Wz_body,Y0.Wx_dot_body,Y0.Wy_dot_body,Y0.Wz_dot_body);
//	printf("Trim:%.6f,%.6f,%.6f,%.6f，%.6f\r\n",U.Throttle,U.Left_Elevator,U.Aileron,U.Rudder,PitchTrim0);
//	printf("Reset:  %.10f,%.10f,%.10f,%.10f,%.10f,%.10f\r\n\n",state.attitudeHPR[0],state.attitudeHPR[1],state.attitudeHPR[2],state.angularVelocityBCS[0],state.angularVelocityBCS[1],state.angularVelocityBCS[2]);
	
}
