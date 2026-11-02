/***********************************************************************************************
    \file    CommLib.c
    \brief

    \version
***********************************************************************************************/
#include "CommLib.h"

/*!
    \brief      小端\大端互相转换
    \param[in]  none
    \param[out] none
    \retval     none
*/
void Little2Big(uint8_t *data, uint8_t len)
{
	uint8_t tmp_data, tmp_len;
	
	tmp_len = 0;
	len--;
	while (tmp_len < len) {
		tmp_data = data[tmp_len];
		data[tmp_len] = data[len];
		data[len] = tmp_data;
		len--;
		tmp_len++;
	}
}

/*!
    \brief      获得某一地址向上数，相应位的值
    \param[in]  none
    \param[out] none
    \retval     none
*/
uint8_t Get_Bit_Value(uint8_t *addr, uint16_t bit_loc)
{
	uint16_t i, j;
	
	i = ((bit_loc + 8) / 8) - 1; // 得到所在的字节索引
	j = bit_loc % 8; // 得到所在字节的位索引
	
	return (addr[i] >> j) & 0x01;
}

/*!
    \brief      BCD码转10进制
    \param[in]  none
    \param[out] none
    \retval     none
*/
uint8_t bcd2bin(uint8_t bcd)
{
	return (bcd - (bcd >> 4) * 6);
}

/*!
    \brief      10进制转BCD码
    \param[in]  none
    \param[out] none
    \retval     none
*/
uint8_t bin2bcd(uint8_t decimal)
{
	return (decimal + (decimal / 10) * 6);
}

/*!
    \brief      从低到高找到值为1的位
    \param[in]  none
    \param[out] none
    \retval     值为1的bit的位置，找到则返回1~32，全为零返回0
*/
uint8_t ffs(uint32_t val)
{
	uint8_t i;
	
	for (i = 0; i < 32; i++) {
		if ((val >> i) & 0x00000001) {
			return (i + 1);
		}
	}
	
	return 0;
}

//月份数据表
uint8_t const table_week[12] = {0, 3, 3, 6, 1, 4, 6, 2, 5, 0, 3, 5}; //月修正数据表
//平年的月份日期表
const uint8_t mon_table[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};

//获得现在是星期几
//功能描述:输入公历日期得到星期(只允许1901-2099年)
//输入参数：公历年月日
//返回值：星期号
uint8_t Date_GetWeek(uint16_t year, uint8_t month, uint8_t day)
{
	uint16_t temp2;
	uint8_t yearH, yearL;
	
	yearH = year / 100;
	yearL = year % 100;
	// 如果为21世纪,年份数加100
	if (yearH > 19) {
		yearL += 100;
	}
	// 所过闰年数只算1900年之后的
	temp2 = yearL + yearL / 4;
	temp2 = temp2 % 7;
	temp2 = temp2 + day + table_week[month - 1];
	
	if ((yearL % 4 == 0) && (month < 3)) {
		temp2--;
	}
	
	return temp2 % 7;
}

//判断是否是闰年函数
//输入:年份
//输出:该年份是不是闰年.1,是.0,不是
uint8_t Date_isLeapYear(uint16_t year)
{
	if (year % 4 == 0) { //必须能被4整除
		if (year % 100 == 0) {
			if (year % 400 == 0) {
				return 1;//如果以00结尾,还要能被400整除
			} else {
				return 0;
			}
		} else {
			return 1;
		}
	} else {
		return 0;
	}
}
