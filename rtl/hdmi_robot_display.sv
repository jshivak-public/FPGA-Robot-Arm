// AI-generated Lab-7 integration scaffold: a pixel-color generator only.
// Display projection is X-Z side view; base yaw is NOT depicted. It draws
// a target square, origin axes, and a validity indicator, not the arm geometry.
// Wire inside an existing, verified HDMI timing/TMDS pipeline from Lab 7.
module hdmi_robot_display (
    input  logic [10:0] pixel_x, pixel_y,
    input  logic        active_video,
    input  logic signed [15:0] target_x_mm, target_z_mm,
    input  logic        target_valid,
    output logic [7:0] red, green, blue
);
    logic signed [31:0] draw_x, draw_y, px, py;
    always_comb begin
        // Origin is (320,360); 1 mm per pixel, no scaling control yet.
        draw_x = 32'sd320 + $signed(target_x_mm);
        draw_y = 32'sd360 - $signed(target_z_mm);
        px = $signed({1'b0,pixel_x});
        py = $signed({1'b0,pixel_y});
        red = 8'd0; green = 8'd0; blue = 8'd0;
        if (active_video) begin
            if ((px == 320) || (py == 360)) begin
                red = 8'd55; green = 8'd55; blue = 8'd55;
            end
            if ((px >= draw_x-4) && (px <= draw_x+4) &&
                (py >= draw_y-4) && (py <= draw_y+4)) begin
                if (target_valid) begin
                    green = 8'hFF; red = 0; blue = 0;
                end else begin
                    red = 8'hFF; green = 0; blue = 0;
                end
            end
        end
    end
endmodule
