#include "UI_driver.h"
#include "judge_receive.h"
#include "def_motor.h"
#include "bsp_dwt.h"
#include "decision.h"
//#include "general_task_include.h"
extern Class1 Class1_inst;
extern float distance;
extern float distance_uart10;

/**
 * @brief  UIframe 数据初始化
 * @note   
 * @param  UIframe指针 SubcontentID子内容ID SenderID发送者ID ReceiverID接收者ID
 * @retval None
 */
 //画ui时该函数只用更新子内容ID
void UIframeInit(UIframe_t *const UIframe,uint16_t SubcontentID,uint16_t SenderID,uint16_t ReceiverID)
{
	UIframe->ext_robot_interaction_data.sender_id=SenderID;
	UIframe->ext_robot_interaction_data.receiver_id=ReceiverID;
    switch(SubcontentID)
	{
		case 0X0100:
					UIframe->ext_robot_interaction_data.data_cmd_id=0X0100;
		break;
		case 0X0101:
			UIframe->ext_robot_interaction_data.data_cmd_id=0X0101;
		break;
		case 0X0102:
			UIframe->ext_robot_interaction_data.data_cmd_id=0X0102;
		break;
		case 0X0103:
			UIframe->ext_robot_interaction_data.data_cmd_id=0X0103;
		break;
		case 0X0104:
			UIframe->ext_robot_interaction_data.data_cmd_id=0X0104;
		break;
		case 0X0110:
			UIframe->ext_robot_interaction_data.data_cmd_id=0X0110;
		break;
		default:
			break;
	}
}
/**
 * @brief  删除图层
 * @note   
 * @param  *LayerDeleteFrame_t，枚举变量OperateType uint8_t 层数
 * @retval None
 */
 void graphic_data_struct_t(ext_interaction_layer_delete_t *const ext_interaction_layer_delete, DeleteType deletetype,uint8_t layer)
{
  ext_interaction_layer_delete->layer=layer;
  ext_interaction_layer_delete->delete_type=deletetype;
}

/**
 * @brief  画直线
 * @note   调用该函数画直线，不负责输出，只将对应数组填满
 * @param  ext_interaction_figure_t *const ext_interaction_figure
           传入一帧的结构体指针
 * @param  operate: 需要进行的操作类型，0-空操作，1-增加，2-修改，3-删除
 * @param  start_x: 直线起始x坐标
 * @param  start_y: 直线起始y坐标
 * @param  end_x: 直线结束x坐标
 * @param  end_y: 直线结束y坐标
 * @param  name:  图形名字(必须3个uint8_t，不够记得补零)
 * @param  width: 线宽
 * @param  layer: 图层
 * @param  color: 颜色
 * @retval 1:配置正确  2:坐标错误 3:图层错误 4:颜色错误 5:name大小不够
 */
uint8_t DrawLine(ext_interaction_figure_t *const ext_interaction_figure,OperateType operate,\
	uint32_t start_x, uint32_t start_y, uint32_t end_x, uint32_t end_y, uint8_t name[], uint32_t width, uint8_t layer,ColorType color)
{
	if(start_x>1920||end_x>1920||start_y>1080||start_y>1080)
		return CoordinateError;
	if(layer>LAYER_NUMBER)
		return LayerError;
	if(color>COLOR_NUMBER)
		return ColorError;
	ext_interaction_figure->figure_name[0]=name[0];//图形名
	ext_interaction_figure->figure_name[1]=name[1];//图形名
	ext_interaction_figure->figure_name[2]=name[2];//图形名
	ext_interaction_figure->operate_tpye=operate;//要进行的操作
	ext_interaction_figure->layer=layer;//图层
	ext_interaction_figure->figure_tpye=GraphicLine;//枚举变量
	ext_interaction_figure->color=color;
	ext_interaction_figure->details_a=0;//无用
	ext_interaction_figure->details_b=0;//无用
	ext_interaction_figure->width=width;
	ext_interaction_figure->start_x=start_x;
	ext_interaction_figure->start_y=start_y;
	ext_interaction_figure->details_c=0;//无用
	ext_interaction_figure->details_d=end_x;
	ext_interaction_figure->details_e=end_y;
	return Success;
}
/**
 * @brief  画矩形
 * @note   调用该函数画矩形
 * @param  ext_interaction_figure_t *const ext_interaction_figure
           传入一帧的结构体指针
 * @param  operate: 需要进行的操作类型，0-空操作，1-增加，2-修改，3-删除
 * @param  start_x: 直线起始x坐标
 * @param  start_y: 直线起始y坐标
 * @param  end_x: 对角顶点 x 坐标
 * @param  end_y: 对角顶点 y 坐标
 * @param  name:  图形名字(必须3个uint8_t，不够记得补零)
 * @param  width: 线宽
 * @param  layer: 图层
 * @param  color: 颜色
 * @retval 1:配置正确  2:坐标错误 3:图层错误 4:颜色错误 5:name大小不够
 */

uint8_t DrawRect(ext_interaction_figure_t *const ext_interaction_figure,OperateType operate,\
	uint32_t start_x, uint32_t start_y, uint32_t end_x, uint32_t end_y, uint8_t name[], uint32_t width, uint8_t layer,ColorType color)
{
	if(start_x>1920||end_x>1920||start_y>1080||start_y>1080)
		return CoordinateError;
	if(layer>LAYER_NUMBER)
		return LayerError;
	if(color>COLOR_NUMBER)
		return ColorError;
	ext_interaction_figure->figure_name[0]=name[0];
	ext_interaction_figure->figure_name[1]=name[1];
	ext_interaction_figure->figure_name[2]=name[2];
	ext_interaction_figure->operate_tpye=operate;
	ext_interaction_figure->layer=layer;
	ext_interaction_figure->figure_tpye=GraphicRect;
	ext_interaction_figure->color=color;
	ext_interaction_figure->details_a=0;
	ext_interaction_figure->details_b=0;
	ext_interaction_figure->width=width;
	ext_interaction_figure->start_x=start_x;
	ext_interaction_figure->start_y=start_y;
	ext_interaction_figure->details_c=0;
	ext_interaction_figure->details_d=end_x;
	ext_interaction_figure->details_e=end_y;
	return Success;
}
/**
 * @brief  画圆
 * @note   调用该函数画圆
 * @param  ext_interaction_figure_t *const ext_interaction_figure
           传入一帧的结构体指针
 * @param  operate: 需要进行的操作类型，0-空操作，1-增加，2-修改，3-删除
 * @param  start_x: 直线起始x坐标
 * @param  start_y: 直线起始y坐标
 * @param  radius: 半径
 * @param  name:  图形名字(必须3个uint8_t，不够记得补零)
 * @param  width: 线宽
 * @param  layer: 图层
 * @param  color: 颜色
 * @retval 1:配置正确  2:坐标错误 3:图层错误 4:颜色错误 5:name大小不够
 */

uint8_t DrawCircle(ext_interaction_figure_t *const ext_interaction_figure,OperateType operate,\
	uint32_t start_x, uint32_t start_y, uint32_t radius, uint8_t name[], uint32_t width, uint8_t layer,ColorType color)
{
	if((start_x+radius)>1920||(int)(start_x-radius)<0\
		||(start_y+radius)>1080||(int)(start_y-radius)<0)
		return CoordinateError;
	if(layer>LAYER_NUMBER)
		return LayerError;
	if(color>COLOR_NUMBER)
		return ColorError;
	ext_interaction_figure->figure_name[0]=name[0];
	ext_interaction_figure->figure_name[1]=name[1];
	ext_interaction_figure->figure_name[2]=name[2];
	ext_interaction_figure->operate_tpye=operate;
	ext_interaction_figure->layer=layer;
	ext_interaction_figure->figure_tpye=GraphicCircle;
	ext_interaction_figure->color=color;
	ext_interaction_figure->details_a=0;
	ext_interaction_figure->details_b=0;
	ext_interaction_figure->width=width;
	ext_interaction_figure->start_x=start_x;
	ext_interaction_figure->start_y=start_y;
	ext_interaction_figure->details_c=radius;
	ext_interaction_figure->details_d=0;
	ext_interaction_figure->details_e=0;
	return Success;
}

/**
 * @brief  画椭圆
 * @note   调用该函数画椭圆
 * @param  ext_interaction_figure_t *const ext_interaction_figure
           传入一帧的结构体指针
 * @param  operate: 需要进行的操作类型，0-空操作，1-增加，2-修改，3-删除
 * @param  start_x: 直线起始x坐标
 * @param  start_y: 直线起始y坐标
 * @param  halfshaft_x: x 半轴长度
 * @param  halfshaft_y: y 半轴长度
 * @param  name:  图形名字(必须3个uint8_t，不够记得补零)
 * @param  width: 线宽
 * @param  layer: 图层
 * @param  color: 颜色
 * @retval 1:配置正确  2:坐标错误 3:图层错误 4:颜色错误 5:name大小不够
 */

uint8_t DrawEllipse(ext_interaction_figure_t *const ext_interaction_figure,OperateType operate,\
	uint32_t start_x, uint32_t start_y, uint32_t halfshaft_x,uint32_t halfshaft_y, uint8_t name[], uint32_t width, uint8_t layer,ColorType color)
{
	if((start_x+halfshaft_x)>1920||(int)(start_x-halfshaft_x)<0\
		||(start_y+halfshaft_y)>1080||(int)(start_y-halfshaft_y)<0)
		return CoordinateError;
	if(layer>LAYER_NUMBER)
		return LayerError;
	if(color>COLOR_NUMBER)
		return ColorError;
	ext_interaction_figure->figure_name[0]=name[0];
	ext_interaction_figure->figure_name[1]=name[1];
	ext_interaction_figure->figure_name[2]=name[2];
	ext_interaction_figure->operate_tpye=operate;
	ext_interaction_figure->layer=layer;
	ext_interaction_figure->figure_tpye=GraphicEllipse;
	ext_interaction_figure->color=color;
	ext_interaction_figure->details_a=0;
	ext_interaction_figure->details_b=0;
	ext_interaction_figure->width=width;
	ext_interaction_figure->start_x=start_x;
	ext_interaction_figure->start_y=start_y;
	ext_interaction_figure->details_c=0;
	ext_interaction_figure->details_d=halfshaft_x;
	ext_interaction_figure->details_e=halfshaft_y;
	return Success;
 
}
/**
 * @brief  画圆弧
 * @note   调用该函数画圆弧
 * @param  ext_interaction_figure_t *const ext_interaction_figure
           传入一帧的结构体指针
 * @param  operate: 需要进行的操作类型，0-空操作，1-增加，2-修改，3-删除
 * @param  start_x: 直线起始x坐标
 * @param  start_y: 直线起始y坐标
 * @param  halfshaft_x: x 半轴长度
 * @param  halfshaft_y: y 半轴长度
 * @param  start_angle: 起始角度
 * @param  end_angle: 终止角度
 * @param  name:  图形名字(必须3个uint8_t，不够记得补零)
 * @param  width: 线宽
 * @param  layer: 图层
 * @param  color: 颜色
 * @retval 1:配置正确  2:坐标错误 3:图层错误 4:颜色错误 5:name大小不够
 */

uint8_t DrawArc(ext_interaction_figure_t *const ext_interaction_figure,OperateType operate,\
	uint32_t start_x, uint32_t start_y, uint32_t halfshaft_x, uint32_t halfshaft_y, uint32_t start_angle, \
    uint32_t end_angle, uint8_t name[], uint32_t width, uint8_t layer,ColorType color)
{
	if(start_x<halfshaft_x||start_x>1920-halfshaft_x\
		||start_y<halfshaft_y||start_y>1080-halfshaft_y)
	    return  CoordinateError;//判断的不是很精确，写解析解太麻烦了
	if(layer>LAYER_NUMBER)
		return LayerError;
	if(color>COLOR_NUMBER)
		return ColorError;
	ext_interaction_figure->figure_name[0]=name[0];
	ext_interaction_figure->figure_name[1]=name[1];
	ext_interaction_figure->figure_name[2]=name[2];
	ext_interaction_figure->operate_tpye=operate;
	ext_interaction_figure->layer=layer;
	ext_interaction_figure->figure_tpye=GraphicArc;
	ext_interaction_figure->color=color;
	ext_interaction_figure->details_a=start_angle;
	ext_interaction_figure->details_b=end_angle;
	ext_interaction_figure->width=width;
	ext_interaction_figure->start_x=start_x;
	ext_interaction_figure->start_y=start_y;
	ext_interaction_figure->details_c=0;
	ext_interaction_figure->details_d=halfshaft_x;
	ext_interaction_figure->details_e=halfshaft_y;
	return Success;
}
/**
 * @brief  画浮点
 * @note   调用该函数画浮点
 * @param  ext_interaction_figure_t *const ext_interaction_figure
           传入一帧的结构体指针
 * @param  operate: 需要进行的操作类型，0-空操作，1-增加，2-修改，3-删除
 * @param  start_x: 起始x坐标
 * @param  start_y: 起始y坐标
 * @param  name:  图形名字(必须3个uint8_t，不够记得补零)
 * @param  width: 线宽
 * @param  size：字体大小
 * @param  layer: 图层
 * @param  contents：浮点数*1000
 * @param  color: 颜色
 * @retval 1:配 	  正确  2:坐标错误 3:图层错误 4:颜色错误 5:name大小不够
 */

uint8_t DrawFloat(ext_interaction_figure_t *const ext_interaction_figure,OperateType operate,\
	uint32_t start_x, uint32_t start_y, uint8_t name[], uint32_t width, uint32_t size,\
    uint8_t layer, uint32_t contents,ColorType color)
{
	
	if(layer>LAYER_NUMBER)
		return LayerError;
	if(color>COLOR_NUMBER)
		return ColorError;
	ext_interaction_figure->figure_name[0]=name[0];
	ext_interaction_figure->figure_name[1]=name[1];
	ext_interaction_figure->figure_name[2]=name[2];
	ext_interaction_figure->operate_tpye=operate;
	ext_interaction_figure->layer=layer;
	ext_interaction_figure->figure_tpye=GraphicFloat;
	ext_interaction_figure->color=color;
	ext_interaction_figure->details_a=size;
	ext_interaction_figure->details_b=0;
	ext_interaction_figure->width=width;
	ext_interaction_figure->start_x=start_x;
	ext_interaction_figure->start_y=start_y;
	ext_interaction_figure->details_c=contents;
	ext_interaction_figure->details_d=(contents>>10);
	ext_interaction_figure->details_e=(contents>>21);
	return Success;
}
/**
 * @brief  画整型
 * @note   调用该函数画整型
 * @param  ext_interaction_figure_t *const ext_interaction_figure
           传入一帧的结构体指针
 * @param  operate: 需要进行的操作类型，0-空操作，1-增加，2-修改，3-删除
 * @param  start_x: 起始x坐标
 * @param  start_y: 起始y坐标
 * @param  name:  图形名字(必须3个uint8_t，不够记得补零)
 * @param  width: 线宽
 * @param  size：字体大小
 * @param  layer: 图层
 * @param  contents：整型
 * @param  color: 颜色
 * @retval 1:配置正确  2:坐标错误 3:图层错误 4:颜色错误 5:name大小不够
 */

uint8_t DrawInt(ext_interaction_figure_t *const ext_interaction_figure,OperateType operate,\
	uint32_t start_x, uint32_t start_y, uint8_t name[], uint32_t width, uint32_t size,\
                    uint8_t layer, uint32_t contents,ColorType color)
{
	if(layer>LAYER_NUMBER)
		return LayerError;
	if(color>COLOR_NUMBER)
		return ColorError;
	ext_interaction_figure->figure_name[0]=name[0];
	ext_interaction_figure->figure_name[1]=name[1];
	ext_interaction_figure->figure_name[2]=name[2];
	ext_interaction_figure->operate_tpye=operate;
	ext_interaction_figure->layer=layer;
	ext_interaction_figure->figure_tpye=GraphicInt;
	ext_interaction_figure->color=color;
	ext_interaction_figure->details_a=size;
	ext_interaction_figure->details_b=0;
	ext_interaction_figure->width=width;
	ext_interaction_figure->start_x=start_x;
	ext_interaction_figure->start_y=start_y;
	ext_interaction_figure->details_c=contents;
	ext_interaction_figure->details_d=(contents>>10);
	ext_interaction_figure->details_e=(contents>>21);
	return Success;
}


/**
 * @brief  画字符型
 * @note   调用该函数画字符型
 * @param  ext_interaction_figure_t *const ext_interaction_figure
           传入一帧的结构体指针
 * @param  operate: 需要进行的操作类型，0-空操作，1-增加，2-修改，3-删除
 * @param  start_x: 起始x坐标
 * @param  start_y: 起始y坐标
 * @param  name:  图形名字(必须3个uint8_t，不够记得补零)
 * @param  width: 线宽
 * @param  size：字体大小
 * @param  layer: 图层
 * @param  contents:字符串
 * @param  len：字符长度
 * @param  color: 颜色
 * @retval 1:配置正确  2:坐标错误 3:图层错误 4:颜色错误 5:name大小不够
 */

uint8_t DrawChar(ext_interaction_character_t *const character_frame,OperateType operate,\
	uint32_t start_x, uint32_t start_y, uint8_t name[], uint32_t width, uint32_t size,\
  uint8_t layer, uint8_t* contents, uint8_t len, ColorType color)
{
	if(layer>LAYER_NUMBER)
		return LayerError;
	if(color>COLOR_NUMBER)
		return ColorError;
	character_frame->character_figure.figure_name[0]=name[0];
	character_frame->character_figure.figure_name[1]=name[1];
	character_frame->character_figure.figure_name[2]=name[2];
	character_frame->character_figure.operate_tpye=operate;
	character_frame->character_figure.layer=layer;
	character_frame->character_figure.figure_tpye=GraphicChar;
	character_frame->character_figure.color=color;
	character_frame->character_figure.details_a=size;
	character_frame->character_figure.details_b=len;
	character_frame->character_figure.width=width;
	character_frame->character_figure.start_x=start_x;
	character_frame->character_figure.start_y=start_y;
	character_frame->character_figure.details_c=0;
	character_frame->character_figure.details_d=0;
	character_frame->character_figure.details_e=0;
	
	//memcpy(character_frame->char_data, contents, len);
	memset(character_frame->char_data, 0,30);
	for(int i=0;i<len;i++)
	{
		character_frame->char_data[i] = contents[i];
	}
	character_frame->char_data[len]=0;
	return Success;
}

/**
 * @brief  非字符帧帧拷贝UI帧
 * @param  非字符帧的数组
 * @param  SubcontentID: 子命令ID
 * @param  UI帧的数组
 * @retval：none
 */
void FigureToUIframe(uint8_t *data_figure,uint16_t SubcontentID,uint8_t *data_UIframe)
{
	switch(SubcontentID)
	{
		//前六字节为子内容ID、发送者ID、接收者ID
		case 0X0100://删除图层
			memcpy(data_UIframe+6,data_figure,2);//复制2字节
		    break;
		case 0X0101://绘制一个图形
			memcpy(data_UIframe+6,data_figure,15);//复制15字节
		    break;
		case 0X0102://绘制两个图形
			memcpy(data_UIframe+6,data_figure,30);//复制30字节
		    break;
		case 0X0103://绘制五个图形
			memcpy(data_UIframe+6,data_figure,75);//复制75字节
		    break;
		case 0X0104://绘制七个图形
			memcpy(data_UIframe+6,data_figure,105);//复制105字节
		    break;
		default:
			break;
	}
}

/**
 * @brief  数据帧拷贝UI帧
 * @param  数据帧的数组
 * @param  SubcontentID: 子命令ID
 * @param  UI帧的数组
 * @retval：none
 */
void CharacterToUIframe(ext_interaction_character_t *data_figure,uint16_t SubcontentID,uint8_t *data_UIframe)
{
	if(SubcontentID == 0x0110)
		memcpy(data_UIframe+6,data_figure,45);
}
/**
 * @brief  UI帧的发送
 * @param  UI的数组
 * @param  SubcontentID: 子命令ID
 * @param  UI帧的数组
 * @retval none
 */
float my_input;
void UIframeTransmit(uint8_t *data_UIframe,uint16_t SubcontentID)
{
//<<<<<<< HEAD
//	RefereeFrame_t RefereeFrame;
//=======
  RefereeFrame_t RefereeFrame;
//>>>>>>> 60ab22328d7deacf036f07cbe4faca8f9f882c28
	U8ArrayClear(RefereeFrame.data,119);
	RefereeFrame.frame_tail=0;
	static uint8_t transmitdata[128];
	U8ArrayClear(transmitdata,128);
	//帧头5字节，2字节datalength和1字节CRC在后面
	RefereeFrame.FrameHeader.SOF=0XA5;//1字节
	RefereeFrame.FrameHeader.seq=0;//1字节
	
	RefereeFrame.cmd_id=0X0301;
	
	switch(SubcontentID)
	{//子内容ID 2字节，发送者ID 2字节，接收者ID 2字节，内容数据段 x字节
		case 0X0100:
		{
			RefereeFrame.FrameHeader.data_length=8;//6+2
		  memcpy(RefereeFrame.data,data_UIframe,8);
			break;
		}
		case 0X0101://画一个图形
//<<<<<<< HEAD
//		{
//=======
		{	
//>>>>>>> 60ab22328d7deacf036f07cbe4faca8f9f882c28
			RefereeFrame.FrameHeader.data_length=21;//6+15
		  memcpy(RefereeFrame.data,data_UIframe,21);
			break;
		}
		case 0X0102://两个图形
		{
			RefereeFrame.FrameHeader.data_length=36;//6+30
//<<<<<<< HEAD
//		  memcpy(RefereeFrame.data,data_UIframe,36);
//=======
	    memcpy(RefereeFrame.data,data_UIframe,36);
//>>>>>>> 60ab22328d7deacf036f07cbe4faca8f9f882c28
			break;
		}
		case 0X0103://五个图形
		{
			RefereeFrame.FrameHeader.data_length=81;//6+75
//<<<<<<< HEAD
//		  memcpy(RefereeFrame.data,data_UIframe,81);
//=======
	    memcpy(RefereeFrame.data,data_UIframe,81);
//>>>>>>> 60ab22328d7deacf036f07cbe4faca8f9f882c28
			break;
		}
		case 0X0104://七个图形
		{
			RefereeFrame.FrameHeader.data_length=111;//6+105
//<<<<<<< HEAD
//		  memcpy(RefereeFrame.data,data_UIframe,111);
//=======
	    memcpy(RefereeFrame.data,data_UIframe,111);
//>>>>>>> 60ab22328d7deacf036f07cbe4faca8f9f882c28
			break;
		}
		case 0X0110://字符型
		{
			RefereeFrame.FrameHeader.data_length=51;//6+45
//<<<<<<< HEAD
//		  memcpy(RefereeFrame.data,data_UIframe,51);
//=======
	    memcpy(RefereeFrame.data,data_UIframe,51);
//>>>>>>> 60ab22328d7deacf036f07cbe4faca8f9f882c28
			break;
		}
	}
	
	RefereeFrame.FrameHeader.seq++;
//<<<<<<< HEAD
//=======
//	
//>>>>>>> 60ab22328d7deacf036f07cbe4faca8f9f882c28
	memcpy(transmitdata,&RefereeFrame,128);
  Append_CRC_Check_Sum(transmitdata, transmitdata[1]);
		static uint32_t iii;
	my_input = DWT_GetDeltaT(&iii);
	HAL_UART_Transmit_DMA(&REFEREE_HUART,transmitdata,(transmitdata[1]+9));
}
/**
 * @brief  数据帧判断有无图形操作协议之外的数字
 * @param  数据帧的数组
 * @param  SubcontentID: 子命令ID
 * @retval：LayerError-6；LayerOk-7；
 */
uint8_t FigureJudge(ext_interaction_figure_t *const ext_interaction_figure,uint16_t SubcontentID)
{
	switch(SubcontentID)
	{
		case 0X0101:
			for(int i=0;i<1;i++)
		{
			if(ext_interaction_figure[i].operate_tpye != OperateNull)
			   return LayerOk;
		}
		    return LayerEmpty;
		    break;
		case 0X0102:
			for(int i=0;i<2;i++)
		{
			if(ext_interaction_figure[i].operate_tpye != OperateNull)
			   return LayerOk;
		}
		     return LayerEmpty;
		     break;
		case 0X0103:
			for(int i=0;i<5;i++)
		{
			if(ext_interaction_figure[i].operate_tpye != OperateNull)
			   return LayerOk;
		}
		    return LayerEmpty;
	        break;
		case 0X0104:
			for(int i=0;i<7;i++)
		{
			if(ext_interaction_figure[i].operate_tpye != OperateNull)
			   return LayerOk;
		}
		    return LayerEmpty;
		    break;

	}
	return LayerMiss;
}

/**
 * @brief  清空UI帧(发送完清除一次)
 * @param  UI帧的数组
 * @retval：none
 */
void UIframeClear(uint8_t *data_UIframe)
{
	memset(data_UIframe, 0, 119);
}

void U8ArrayClear(uint8_t *array, int size)
{
	memset(array,0,size);
}



/*---------------------------------------------------UI region-------------------------------------------*/
UIframe_t UIframe;
UIframe_t *_UIframe = &UIframe;
extern SuperCapacity superCapacity;
//static void LEDUpdate(void);

#define UI_CAP_BAR_START_X 600.0f
#define UI_CAP_BAR_END_X 1320.0f
#define UI_CAP_BAR_MAX_V 28.0f
#define UI_CAP_VOLT_TEXT_X 1340U
#define UI_CAP_VOLT_TEXT_Y 210U
#define UI_CAP_VOLT_TEXT_SIZE 20U
#define UI_CAP_VOLT_TEXT_WIDTH 2U
#define UI_CAP_VOLT_MAX_DISPLAY_DV 999U
#define UI_DISTANCE_TEXT_X 80U
#define UI_DISTANCE_LEFT_TEXT_Y 760U
#define UI_DISTANCE_RIGHT_TEXT_Y 730U
#define UI_DISTANCE_TEXT_SIZE 20U
#define UI_DISTANCE_TEXT_WIDTH 2U
#define UI_DISTANCE_MAX_DISPLAY_MM 9999U

static uint32_t UiCapBarEndX(float cap_volt)
{
	float ratio = cap_volt / UI_CAP_BAR_MAX_V;

	if (ratio < 0.0f) {
		ratio = 0.0f;
	} else if (ratio > 1.0f) {
		ratio = 1.0f;
	}

	return (uint32_t)(UI_CAP_BAR_START_X +
		(UI_CAP_BAR_END_X - UI_CAP_BAR_START_X) * ratio);
}

static void DrawFollowText(ext_interaction_character_t *const character_frame,
	OperateType operate)
{
	uint8_t *uname = (uint8_t *)"flw";

	if (SystemState.forward == BACK) {
		DrawChar(character_frame, operate, 880, 770, uname, 3, 24, 4,
			(uint8_t *)"FOLLOW:BACK", 11, ColorCyan);
	} else {
		DrawChar(character_frame, OperateDelete, 880, 770, uname, 3, 24, 4,
			(uint8_t *)"FOLLOW:BACK", 11, ColorCyan);
	}
}

// @brief ui任务函数
static uint32_t UiDistanceToMm(float distance_mm)
{
	if (distance_mm < 0.0f) {
		return 0U;
	}
	if (distance_mm > (float)UI_DISTANCE_MAX_DISPLAY_MM) {
		return UI_DISTANCE_MAX_DISPLAY_MM;
	}
	return (uint32_t)(distance_mm + 0.5f);
}

static uint8_t UiBuildDistanceText(uint8_t *text, const char *label,
	float distance_mm)
{
	uint8_t len = 0U;
	uint32_t value = UiDistanceToMm(distance_mm);
	char digits[10];
	uint8_t digit_count = 0U;

	while ((*label != '\0') && (len < 29U)) {
		text[len++] = (uint8_t)*label++;
	}

	do {
		digits[digit_count++] = (char)('0' + (value % 10U));
		value /= 10U;
	} while ((value != 0U) && (digit_count < sizeof(digits)));

	while ((digit_count > 0U) && (len < 29U)) {
		text[len++] = (uint8_t)digits[--digit_count];
	}

	return len;
}

static void DrawDistanceText(ext_interaction_character_t *const character_frame,
	OperateType operate, uint8_t *name, const char *label, float distance_mm,
	uint32_t y)
{
	uint8_t text[30];
	uint8_t len = UiBuildDistanceText(text, label, distance_mm);

	DrawChar(character_frame, operate, UI_DISTANCE_TEXT_X, y, name,
		UI_DISTANCE_TEXT_WIDTH, UI_DISTANCE_TEXT_SIZE, 5, text, len, ColorCyan);
}

static uint32_t UiCapVoltToDecivolt(float cap_volt)
{
	if (cap_volt < 0.0f) {
		return 0U;
	}

	cap_volt = cap_volt * 10.0f + 0.5f;
	if (cap_volt > (float)UI_CAP_VOLT_MAX_DISPLAY_DV) {
		return UI_CAP_VOLT_MAX_DISPLAY_DV;
	}

	return (uint32_t)cap_volt;
}

static uint8_t UiAppendUint(uint8_t *text, uint8_t len, uint32_t value)
{
	char digits[10];
	uint8_t digit_count = 0U;

	do {
		digits[digit_count++] = (char)('0' + (value % 10U));
		value /= 10U;
	} while ((value != 0U) && (digit_count < sizeof(digits)));

	while ((digit_count > 0U) && (len < 29U)) {
		text[len++] = (uint8_t)digits[--digit_count];
	}

	return len;
}

static void DrawCapVoltText(ext_interaction_character_t *const character_frame,
	OperateType operate)
{
	uint8_t text[30];
	uint8_t len = 0U;
	uint8_t *uname = (uint8_t *)"cvt";
	uint32_t decivolt = UiCapVoltToDecivolt(superCapacity.cap_volt);
	uint32_t integer = decivolt / 10U;
	uint32_t fraction = decivolt % 10U;
	const char *prefix = "CAP:";

	while ((*prefix != '\0') && (len < 29U)) {
		text[len++] = (uint8_t)*prefix++;
	}

	len = UiAppendUint(text, len, integer);
	if (len < 29U) {
		text[len++] = (uint8_t)'.';
	}
	if (len < 29U) {
		text[len++] = (uint8_t)('0' + fraction);
	}
	if (len < 29U) {
		text[len++] = (uint8_t)'V';
	}

	DrawChar(character_frame, operate, UI_CAP_VOLT_TEXT_X, UI_CAP_VOLT_TEXT_Y,
		uname, UI_CAP_VOLT_TEXT_WIDTH, UI_CAP_VOLT_TEXT_SIZE, 5, text, len,
		ColorCyan);
}

// @brief ui task function
// @param argument
void UIOperationTask(void *argument)
{
    TickType_t xPreviousWakeTime;
    static uint16_t task_counter = 0;
    (void)argument;
    xPreviousWakeTime = xTaskGetTickCount();
    while (1)
    {
        (void)runtime_task_period_sample(&RuntimeMonitor.ui_task,
                                         &RuntimeMonitor.ui_task_probe,
                                         0.006f);
        /*客户端UI更新*/
       //
			if(task_counter % 4 == 0)
         UiOperation(); 
        /*任务状态更新*/
        task_counter++;
			//uxTaskGetStackHighWaterMark()
        vTaskDelayUntil(&xPreviousWakeTime, 6);
    }
}


/**
 * @brief  获取发送端，接收端id
 * @note
 * @param  SenderID发送者ID ReceiverID接收者ID
 * @retval None
 */
static void idObtain(uint16_t *receiver_id, uint16_t *sender_id)
{
    if (ext_game_robot_status.robot_id != 0)
    {
        *sender_id = ext_game_robot_status.robot_id; // 发送方id

        if (ext_game_robot_status.robot_id < 100)
            *receiver_id = (ext_game_robot_status.robot_id | 0x0100);
        else
            *receiver_id = ext_game_robot_status.robot_id + 256;
    }
}

/**
 * @brief  ui绘制函数
 * @note
 * @param  none
 * @retval None
 */
void UiOperation()
{
    static uint8_t ui = 0;
    static uint8_t InitFlag = 0;
    if (ui % 60 < 12)
        UiInit(&ui);
    else
        FrameUpdate(&ui);
    ui++;
}

/**
* @brief  ui初始化，操作类型为OperateAdd
 * @note   除字符类型外，其他类型均把全部图形画完再发送，字符类型画一个发一个
 * @param  none
 * @retval None
 */
extern uint16_t mechanical_angle;
extern uint8_t buffmode;

static void UiInit(uint8_t * ui)
{
	uint8_t* uname;//uint8_t数组，必须三字节
	uint16_t subcontent_id = 0;
	uint8_t TransmitOk = 0;
	
	uint16_t sender_id, receiver_id;
	idObtain(&receiver_id, &sender_id);
	
	uint8_t index = *ui % 12;

	switch(index)
	{
		case 4:
		case 0:
		{
			subcontent_id = 0x0104;//画7个图形以减少case
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			
			//飞坡线
			InteractionFigure4Frame_t figure0;
			U8ArrayClear(figure0.data, 105);
			
			uname=(unsigned char*)"sll";
			DrawLine(&figure0.ext_interaction_figure_4.interaction_figure[0],\
						 OperateAdd, 795, 385, 853, 534, uname, 5, 0, ColorGreen);
			
			uname=(unsigned char*)"srl";
			DrawLine(&figure0.ext_interaction_figure_4.interaction_figure[1],\
						 OperateAdd, 1125, 385, 1067, 534, uname, 5, 0, ColorGreen);
			
			//初始化电容条
			uname = (unsigned char*)"sco";
			DrawRect(&figure0.ext_interaction_figure_4.interaction_figure[2],\
					 OperateAdd, 600, 200, 600, 219, uname, 3, 0, ColorGreen);
			
			uname = (unsigned char*)"sci";
			DrawLine(&figure0.ext_interaction_figure_4.interaction_figure[3],\
					 OperateAdd,  600, 210,600, 210, uname, 20, 0, ColorGreen);
					 
			FigureToUIframe(figure0.data, subcontent_id, _UIframe->data);
			if(FigureJudge(figure0.ext_interaction_figure_4.interaction_figure,\
				subcontent_id) == LayerOk)
			
			{
				UIframeTransmit(_UIframe->data, subcontent_id);
				UIframeClear(_UIframe->data);
			}
			break;
		}
		case 5:
		case 1:
		{
			subcontent_id = 0x0104;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
				
			InteractionFigure4Frame_t figure1;
			U8ArrayClear(figure1.data, 105);
			
			//相机边框
			uname = (unsigned char*)"brd";
			DrawRect(&figure1.ext_interaction_figure_4.interaction_figure[0],\
						 OperateAdd,  710, 300, 1210, 748, uname, 2, 1, ColorAmaranth);
			
			//7米打符
			if(ext_projectile_allowance.projectile_allowance_17mm > 20)
			{
				uname = (unsigned char*)"so7";
				DrawLine(&figure1.ext_interaction_figure_4.interaction_figure[1],\
							 OperateAdd,  955, 415, 955, 525, uname, 2, 1, ColorGreen);
				
				uname = (unsigned char*)"uo7";
				DrawLine(&figure1.ext_interaction_figure_4.interaction_figure[2],\
							 OperateAdd,  945, 465, 965, 465, uname, 2, 1, ColorGreen);
							 
				uname = (unsigned char*)"so3";
				DrawLine(&figure1.ext_interaction_figure_4.interaction_figure[3],\
							 OperateAdd,  945, 485, 965, 485, uname, 2, 1, ColorGreen);
			}
			else
			{
				uname = (unsigned char*)"so7";
				DrawLine(&figure1.ext_interaction_figure_4.interaction_figure[1],\
							 OperateAdd,  955, 415, 955, 525, uname, 2, 1, ColorOrange);
				
				uname = (unsigned char*)"uo7";
				DrawLine(&figure1.ext_interaction_figure_4.interaction_figure[2],\
							 OperateAdd,  945, 465, 965, 465, uname, 2, 1, ColorOrange);
							 
				uname = (unsigned char*)"so3";
				DrawLine(&figure1.ext_interaction_figure_4.interaction_figure[3],\
							 OperateAdd,  945, 485, 965, 485, uname, 2, 1, ColorOrange);
			}
			
				FigureToUIframe(figure1.data, subcontent_id, _UIframe->data);
				if(FigureJudge(figure1.ext_interaction_figure_4.interaction_figure,\
					subcontent_id) == LayerOk)
				{
					UIframeTransmit(_UIframe->data, subcontent_id);
					UIframeClear(_UIframe->data);
				}
				break;
		}
		case 6:
		case 2:
		{
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char2;
			U8ArrayClear(char2.char_data, 30);
			
			uname = (unsigned char*)"wrn";
			if(ext_projectile_allowance.projectile_allowance_17mm > 10)
				DrawChar(&char2, OperateAdd, 912, 280, uname, 2, 20, 2, (uint8_t*)"WARNING", 8, ColorOrange);

			CharacterToUIframe(&char2, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;
		}
		case 3:
		{//算法状态
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char3;
			U8ArrayClear(char3.char_data, 30);
			
			uname = (unsigned char*)"alg";
			if(buffmode==0x00)
			{
				DrawChar(&char3, OperateAdd, 890, 250, uname, 2, 20, 3, (uint8_t*)"COM_FALL", 8, ColorYellow);
			}
			else if(buffmode==0x11)
			{
				DrawChar(&char3, OperateAdd, 890, 250	, uname, 2, 20, 3, (uint8_t*)"NO_CAMERA", 9, ColorYellow);
			}
			else if(buffmode==0x22)
			{
				DrawChar(&char3, OperateAdd, 890, 250	, uname, 2, 20, 3, (uint8_t*)"NO_TARGET", 9, ColorYellow);
			}	
			else if(buffmode==0x33)
			{
				DrawChar(&char3, OperateAdd, 890, 250	, uname, 2, 20, 3, (uint8_t*)"FIND_TARGET", 11, ColorYellow);
			}	
			CharacterToUIframe(&char3, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;
		}
		case 7:
		{
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char7;
			U8ArrayClear(char7.char_data, 30);
			
			uname = (unsigned char*)"lck";
			if(Class1_inst.locked)
			{
				DrawChar(&char7, OperateAdd, 915, 165, uname, 2, 20, 7, (uint8_t*)"LOCKED", 6, ColorYellow);
			}
			else
			{
				DrawChar(&char7, OperateAdd, 915, 165, uname, 2, 20, 7, (uint8_t*)"UNLOCKED", 8, ColorYellow);
			}
			CharacterToUIframe(&char7, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;		
		}
		case 8:
		{
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char8;
			U8ArrayClear(char8.char_data, 30);

			DrawFollowText(&char8, OperateAdd);
			CharacterToUIframe(&char8, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;
		}
		case 9:
		{
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char9;
			U8ArrayClear(char9.char_data, 30);

			uname = (unsigned char*)"dlf";
			DrawDistanceText(&char9, OperateAdd, uname,
				"distance_LEFT:", distance, UI_DISTANCE_LEFT_TEXT_Y);
			CharacterToUIframe(&char9, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;
		}
		case 10:
		{
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char10;
			U8ArrayClear(char10.char_data, 30);

			uname = (unsigned char*)"drt";
			DrawDistanceText(&char10, OperateAdd, uname,
				"distance_RIGHT:", distance_uart10, UI_DISTANCE_RIGHT_TEXT_Y);
			CharacterToUIframe(&char10, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;
		}
		case 11:
		{
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char11;
			U8ArrayClear(char11.char_data, 30);

			DrawCapVoltText(&char11, OperateAdd);
			CharacterToUIframe(&char11, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;
		}

		default:
			break;
	}
}

/**
* @brief  ui更新，操作类型为OperateChange
 * @note   除字符类型外，其他类型均把全部图形画完再发送，字符类型画一个发一个
 * @param  none
 * @retval None
 */
static void FrameUpdate(uint8_t *ui)
{
	
	//需要画继续加，最多加到case 11
	uint8_t* uname;//uint8_t数组，必须三字节
	uint16_t subcontent_id = 0;
	uint8_t TransmitOk = 0;
	
	uint16_t sender_id, receiver_id;
	idObtain(&receiver_id, &sender_id);
	
	uint8_t index = *ui % 12;//需要继续画改分频

	switch(index)
	{
		case 4:
		case 0:
		{
			subcontent_id = 0x0104;//画7个图形以减少case
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			
			InteractionFigure4Frame_t figure0;
			U8ArrayClear(figure0.data,105);
			
			//飞坡线
			
			uname=(unsigned char*)"sll";
			DrawLine(&figure0.ext_interaction_figure_4.interaction_figure[0],\
						 OperateChange, 795, 385, 853, 534, uname, 5, 0, ColorGreen);
			
			uname=(unsigned char*)"srl";
			DrawLine(&figure0.ext_interaction_figure_4.interaction_figure[1],\
						 OperateChange, 1125, 385, 1067, 534, uname, 5, 0, ColorGreen);
			
			//更新电容条
			uname = (unsigned char*)"sco";
			DrawRect(&figure0.ext_interaction_figure_4.interaction_figure[2],\
					 OperateChange, 600, 200, 1320, 219, uname, 3, 0, ColorGreen);
			
			uname = (unsigned char*)"sci";

			DrawLine(&figure0.ext_interaction_figure_4.interaction_figure[3],\
					 OperateChange, 600, 210, UiCapBarEndX(superCapacity.cap_volt), 210, uname, 20, 0, ColorGreen);
					 
			//打车准星
			uname = (unsigned char*)"st3";//三米准星
			DrawRect(&figure0.ext_interaction_figure_4.interaction_figure[4],\
								 OperateDelete, 945, 465, 975, 495, uname, 1, 0, Colorwhite);
				
			uname = (unsigned char*)"st5";//五米准星
			DrawRect(&figure0.ext_interaction_figure_4.interaction_figure[5],\
								 OperateDelete,  950, 460, 970, 480, uname, 1, 0, Colorwhite);
				
			uname = (unsigned char*)"st8";//八米准星
			DrawRect(&figure0.ext_interaction_figure_4.interaction_figure[6],\
								 OperateDelete,  955, 445, 965, 455, uname, 1, 0, Colorwhite);
			
			FigureToUIframe(figure0.data, subcontent_id, _UIframe->data);
			if(FigureJudge(figure0.ext_interaction_figure_4.interaction_figure,\
				subcontent_id) == LayerOk)
			
			{
				UIframeTransmit(_UIframe->data, subcontent_id);
				UIframeClear(_UIframe->data);
			}
			break;
		}
		case 5:
		case 1:
		{
			subcontent_id = 0x0104;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
				
			InteractionFigure4Frame_t figure1;
			U8ArrayClear(figure1.data,105);
				
			//相机边框
			uname = (unsigned char*)"brd";
			DrawRect(&figure1.ext_interaction_figure_4.interaction_figure[0],\
						 OperateChange,  710, 300, 1210, 748, uname, 2, 1, ColorAmaranth);
			
			//7米打符
			if(ext_projectile_allowance.projectile_allowance_17mm > 20)
			{
				uname = (unsigned char*)"so7";
				DrawLine(&figure1.ext_interaction_figure_4.interaction_figure[1],\
							 OperateChange,  955, 415, 955, 525, uname, 2, 1, ColorGreen);
				
				uname = (unsigned char*)"uo7";
				DrawLine(&figure1.ext_interaction_figure_4.interaction_figure[2],\
							 OperateChange,  945, 465, 965, 465, uname, 2, 1, ColorGreen);
					
				uname = (unsigned char*)"so3";
				DrawLine(&figure1.ext_interaction_figure_4.interaction_figure[3],\
							 OperateChange,  945, 485, 965, 485, uname, 2, 1, ColorGreen);
			}
			else
			{
				uname = (unsigned char*)"so7";
				DrawLine(&figure1.ext_interaction_figure_4.interaction_figure[1],\
							 OperateChange,  955, 415, 955, 525, uname, 2, 1, ColorOrange);
				
				uname = (unsigned char*)"uo7";
				DrawLine(&figure1.ext_interaction_figure_4.interaction_figure[2],\
							 OperateChange,  945, 465, 965, 465, uname, 2, 1, ColorOrange);
					
				uname = (unsigned char*)"so3";
				DrawLine(&figure1.ext_interaction_figure_4.interaction_figure[3],\
							 OperateChange,  945, 485, 965, 485, uname, 2, 1, ColorOrange);
			}
			FigureToUIframe(figure1.data, subcontent_id, _UIframe->data);
			if(FigureJudge(figure1.ext_interaction_figure_4.interaction_figure,\
				subcontent_id) == LayerOk)
			{
				UIframeTransmit(_UIframe->data, subcontent_id);
				UIframeClear(_UIframe->data);
			}
			break;
		}
		case 6:
		case 2:
		{
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char2;
			U8ArrayClear(char2.char_data, 30);
			
			uname = (unsigned char*)"wrn";
			if(ext_projectile_allowance.projectile_allowance_17mm > 20)
				DrawChar(&char2, OperateChange, 912, 280, uname, 2, 20, 2, (uint8_t*)"WARNING", 8, ColorOrange);
			else
				DrawChar(&char2, OperateDelete, 912, 280, uname, 2, 20, 2, (uint8_t*)"WARNING", 8, ColorOrange);

			CharacterToUIframe(&char2, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;
		}
		case 3:
		{//算法状态
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char3;
			U8ArrayClear(char3.char_data,30);
			
			uname = (unsigned char*)"alg";
			if(buffmode==0x00)
			{
				DrawChar(&char3, OperateChange, 890, 250, uname, 2, 20, 3, (uint8_t*)"COM_FALL", 8, ColorYellow);
			}
			else if(buffmode==0x11)
			{
				DrawChar(&char3, OperateChange, 890, 250	, uname, 2, 20, 3, (uint8_t*)"NO_CAMERA", 9, ColorYellow);
			}
			else if(buffmode==0x22)
			{
				DrawChar(&char3, OperateChange, 890, 250	, uname, 2, 20, 3, (uint8_t*)"NO_TARGET", 9, ColorYellow);
			}	
			else if(buffmode==0x33)
			{
				DrawChar(&char3, OperateChange, 890, 250	, uname, 2, 20, 3, (uint8_t*)"FIND_TARGET", 11, ColorYellow);
			}	
			CharacterToUIframe(&char3, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;
		}
		case 7:
		{
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char7;
			U8ArrayClear(char7.char_data, 30);
			
			uname = (unsigned char*)"lck";
			if(Class1_inst.locked)
			{
				DrawChar(&char7, OperateChange, 915, 165, uname, 2, 20, 7, (uint8_t*)"LOCKED", 6, ColorYellow);
			}
			else
			{
				DrawChar(&char7, OperateChange, 915, 165, uname, 2, 20, 7, (uint8_t*)"UNLOCKED", 8, ColorYellow);
			}
			CharacterToUIframe(&char7, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;		
		}
		case 8:
		{
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char8;
			U8ArrayClear(char8.char_data, 30);

			DrawFollowText(&char8, OperateChange);
			CharacterToUIframe(&char8, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;
		}
		case 9:
		{
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char9;
			U8ArrayClear(char9.char_data, 30);

			uname = (unsigned char*)"dlf";
			DrawDistanceText(&char9, OperateChange, uname,
				"distance_LEFT:", distance, UI_DISTANCE_LEFT_TEXT_Y);
			CharacterToUIframe(&char9, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;
		}
		case 10:
		{
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char10;
			U8ArrayClear(char10.char_data, 30);

			uname = (unsigned char*)"drt";
			DrawDistanceText(&char10, OperateChange, uname,
				"distance_RIGHT:", distance_uart10, UI_DISTANCE_RIGHT_TEXT_Y);
			CharacterToUIframe(&char10, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;
		}
		case 11:
		{
			subcontent_id = 0x0110;
			UIframeInit(_UIframe, subcontent_id, sender_id, receiver_id);
			ext_interaction_character_t char11;
			U8ArrayClear(char11.char_data, 30);

			DrawCapVoltText(&char11, OperateChange);
			CharacterToUIframe(&char11, subcontent_id, _UIframe->data);
			UIframeTransmit(_UIframe->data, subcontent_id);
			UIframeClear(_UIframe->data);
			break;
		}

	
		default:
			break;
	}
	//需要画继续加，最多加到case 11

}
