// Isolated Zenoh peer-churn regression probe. Never joins the robot router.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "zenoh.h"
static void received(z_loaned_sample_t *sample, void *arg) {}
static int open_session(z_owned_session_t *s, const char *mode) {
    z_owned_config_t c; z_config_default(&c);
    if (getenv("TEST_CLIENT") && strcmp(mode,"\"router\"")) {
        mode="\"client\"";
        zc_config_insert_json5(z_loan_mut(c), "scouting/gossip/enabled", "false");
        zc_config_insert_json5(z_loan_mut(c), "transport/link/tx/queue/congestion_control/block/wait_before_close", "1000000");
    }
    zc_config_insert_json5(z_loan_mut(c), "mode", mode);
    zc_config_insert_json5(z_loan_mut(c), "scouting/multicast/enabled", "false");
    zc_config_insert_json5(z_loan_mut(c), "connect/endpoints", strcmp(mode,"\"router\"") ? "[\"tcp/127.0.0.1:17447\"]" : "[]");
    zc_config_insert_json5(z_loan_mut(c), "listen/endpoints", strcmp(mode,"\"router\"") ? "[\"tcp/127.0.0.1:0\"]" : "[\"tcp/127.0.0.1:17447\"]");
    return z_open(s,z_move(c),NULL);
}
int main(int argc,char **argv) {
    setbuf(stdout,NULL); zc_init_log_from_env_or("error");
    if(argc<2)return 2;
    if(!strcmp(argv[1],"router")){z_owned_session_t s;if(open_session(&s,"\"router\""))return 3; puts("READY");for(;;)sleep(1);}
    z_view_keyexpr_t k;z_view_keyexpr_from_str(&k,"camera-regression/frame");
    if(!strcmp(argv[1],"pub")){
        z_owned_session_t s;if(open_session(&s,"\"peer\""))return 3;
        ze_owned_advanced_publisher_t p;ze_advanced_publisher_options_t o;ze_advanced_publisher_options_default(&o);
        if(ze_declare_advanced_publisher(z_loan(s),&p,z_loan(k),&o))return 4;
        char frame[4096]={0};
        for(unsigned i=0;;i++){z_owned_bytes_t b;z_bytes_copy_from_buf(&b,(const unsigned char*)frame,sizeof(frame));if(ze_advanced_publisher_put(z_loan(p),z_move(b),NULL))return 5;if(i%100==0)printf("PUT %u\n",i);usleep(5000);}
    }
    for(unsigned i=0;;i++){
        z_owned_session_t s;if(open_session(&s,"\"peer\""))return 3;
        z_owned_closure_sample_t cb;z_closure(&cb,received,NULL,NULL);
        z_owned_subscriber_t sub;if(z_declare_subscriber(z_loan(s),&sub,z_loan(k),z_move(cb),NULL))return 4;
        usleep(20000);z_drop(z_move(sub));z_drop(z_move(s));printf("CYCLE %u\n",i);usleep(20000);
    }
}
