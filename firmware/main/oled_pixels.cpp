#include "oled.hpp"
#include <cstdio>
#include <cstring>
namespace mr6 {
void oledLines(const OledStatus& s,char (&l)[8][22]){
    std::snprintf(l[0],22,"MR6 S3A CMD ANGLES");
    std::snprintf(l[1],22,"%s %s %s",s.automatic?"AUTO":"TEACH",s.power==2?"ON":s.power==1?"WAIT":"OFF",s.alarm?"ALARM":"");
    for(unsigned row=0;row<3;++row){
        const unsigned n=row*2;
        std::snprintf(l[row+2],22,"J%u:%6.1f J%u:%6.1f",n+1,s.commanded_tenths[n]/10.0,n+2,s.commanded_tenths[n+1]/10.0);
    }
    if(s.supply_valid)std::snprintf(l[5],22,"V:%5.2f I:%6.2f A",s.millivolts/1000.0,s.milliamps/1000.0);
    else std::snprintf(l[5],22,"SUPPLY UNKNOWN");
    std::snprintf(l[6],22,"STOP %s PG %s",s.stop_ok?"OK":"OPEN",s.pg?"ON":"OFF");
    std::snprintf(l[7],22,"%s",s.alarm?"CHECK WEB ALARM":"COMMAND NOT FEEDBACK");
}
// Compact 5x7 uppercase glyphs; 6th column is spacing. SSD1306 page addressing.
static const uint8_t digits[10][5]={
 {62,81,73,69,62},{0,66,127,64,0},{98,81,73,73,70},{34,65,73,73,54},{24,20,18,127,16},
 {39,69,69,69,57},{60,74,73,73,48},{1,113,9,5,3},{54,73,73,73,54},{6,73,73,41,30}};
static const uint8_t letters[26][5]={
 {126,9,9,9,126},{127,73,73,73,54},{62,65,65,65,34},{127,65,65,34,28},{127,73,73,73,65},{127,9,9,9,1},
 {62,65,73,73,122},{127,8,8,8,127},{0,65,127,65,0},{32,64,65,63,1},{127,8,20,34,65},{127,64,64,64,64},
 {127,2,12,2,127},{127,4,8,16,127},{62,65,65,65,62},{127,9,9,9,6},{62,65,81,33,94},{127,9,25,41,70},
 {38,73,73,73,50},{1,1,127,1,1},{63,64,64,64,63},{31,32,64,32,31},{63,64,56,64,63},{99,20,8,20,99},
 {3,4,120,4,3},{97,81,73,69,67}};
void oledPixels(const char (&l)[8][22],uint8_t (&b)[1024]){
    std::memset(b,0,sizeof b);
    for(unsigned page=0;page<8;++page)for(unsigned col=0;col<21&&l[page][col];++col){
        const char c=l[page][col];const uint8_t* glyph=nullptr;
        if(c>='0'&&c<='9')glyph=digits[c-'0'];else if(c>='A'&&c<='Z')glyph=letters[c-'A'];
        for(unsigned x=0;x<5;++x){uint8_t v=0;if(glyph)v=glyph[x];else if(c=='-'&&x>0&&x<4)v=8;else if(c=='.'&&x==2)v=64;else if(c==':'&&x==2)v=36;b[page*128+col*6+x]=v;}
    }
}
}
