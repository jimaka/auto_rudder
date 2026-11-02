/***********************************************************************************************
    \file    CommLib.h
    \brief

    \version
***********************************************************************************************/
#ifndef _COMMLIB_H_
#define _COMMLIB_H_

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdarg.h>
#include <stdalign.h>
#include <stdnoreturn.h>
#include <string.h>
#include <math.h>

typedef union {
	uint8_t Byte;
	struct {
		uint8_t bit0 : 1;
		uint8_t bit1 : 1;
		uint8_t bit2 : 1;
		uint8_t bit3 : 1;
		uint8_t bit4 : 1;
		uint8_t bit5 : 1;
		uint8_t bit6 : 1;
		uint8_t bit7 : 1;
	} Bits;
} un_Byte;

typedef union {
	uint16_t HalfWord;
	uint8_t Bytes[2];
	struct {
		uint8_t bit0 : 1;
		uint8_t bit1 : 1;
		uint8_t bit2 : 1;
		uint8_t bit3 : 1;
		uint8_t bit4 : 1;
		uint8_t bit5 : 1;
		uint8_t bit6 : 1;
		uint8_t bit7 : 1;
	
		uint8_t bit8 : 1;
		uint8_t bit9 : 1;
		uint8_t bit10 : 1;
		uint8_t bit11 : 1;
		uint8_t bit12 : 1;
		uint8_t bit13 : 1;
		uint8_t bit14 : 1;
		uint8_t bit15 : 1;
	} Bits;
} un_HalfWord;

typedef union {
	uint32_t Word;
	uint8_t Bytes[4];
	struct {
		uint8_t bit0 : 1;
		uint8_t bit1 : 1;
		uint8_t bit2 : 1;
		uint8_t bit3 : 1;
		uint8_t bit4 : 1;
		uint8_t bit5 : 1;
		uint8_t bit6 : 1;
		uint8_t bit7 : 1;
	
		uint8_t bit8 : 1;
		uint8_t bit9 : 1;
		uint8_t bit10 : 1;
		uint8_t bit11 : 1;
		uint8_t bit12 : 1;
		uint8_t bit13 : 1;
		uint8_t bit14 : 1;
		uint8_t bit15 : 1;
		
		uint8_t bit16 : 1;
		uint8_t bit17 : 1;
		uint8_t bit18 : 1;
		uint8_t bit19 : 1;
		uint8_t bit20 : 1;
		uint8_t bit21 : 1;
		uint8_t bit22 : 1;
		uint8_t bit23 : 1;
	
		uint8_t bit24 : 1;
		uint8_t bit25 : 1;
		uint8_t bit26 : 1;
		uint8_t bit27 : 1;
		uint8_t bit28 : 1;
		uint8_t bit29 : 1;
		uint8_t bit30 : 1;
		uint8_t bit31 : 1;
	} Bits;
} un_Word;

typedef union {
	uint64_t DoubleWord;
	uint8_t Bytes[8];
	struct {
		un_Byte byte[8];
	} UnBytes;
} un_DoubleWord;

// 日期时间数据构体定义
typedef struct {
	uint16_t year; // 年
	uint8_t month; // 月
	uint8_t day; // 日
	
	uint8_t hour; // 时
	uint8_t minute; // 分
	uint8_t second; // 秒
} stCalendar;

#define BIT(x) (1 << (x))
#define BIT_ULL(nr) (1ULL << (nr))
#define GENMASK(h, l) (((~0UL) << (l)) & (~0UL >> (sizeof(long) * 8 - 1 - (h))))
#define GENMASK_ULL(h, l)                                                      \
	(((~0ULL) << (l)) & (~0ULL >> (sizeof(long long) * 8 - 1 - (h))))

#define MAKEWORD(H, L)      ((uint16_t)(((uint8_t)(((uint32_t)(L)) & 0xff)) | ((uint16_t)((uint8_t)(((uint32_t)(H)) & 0xff))) << 8))

#define GetCharBit(a, b)    do{a &= (1<<b);}while(0)
#define SetCharBit(a, b)    do{a |= (1<<b);}while(0)
#define ClearCharBit(a, b)  do{a &= (a^(1<<b));}while(0)

void Little2Big(uint8_t *data, uint8_t len);
uint8_t Get_Bit_Value(uint8_t *addr, uint16_t bit_loc);
uint8_t bcd2bin(uint8_t bcd);
uint8_t bin2bcd(uint8_t decimal);
uint8_t ffs(uint32_t val);
uint8_t Date_GetWeek(uint16_t year, uint8_t month, uint8_t day);
uint8_t Date_isLeapYear(uint16_t year);

#endif /* END */
