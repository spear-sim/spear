#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

#
# Steps to run before moving the Perforce server's persistent EBS volumes to a new EC2 instance launched from a newer
# AMI. This script only handles instances whose ~/.spconfig declares SERVER_TYPE "perforce" (see
# spear.server.get_remote_spconfig(...)). We first run the steps that apply to any Linux instance (see
# run_server_default_pre_update.py), and then the Perforce-specific steps.
#
# Every step is read-only: we only call AWS "describe" APIs, open read-only SSH sessions, and run read-only Perforce
# commands (p4 login only saves a ticket on this machine). We stop at the first failed step, because later steps
# assume earlier ones succeeded. If every step succeeds, we save the same files as run_server_default_pre_update.py
# (where args.json also includes --p4-admin-user, --p4-bin, and --p4-port) to --local-output-dir/<aws-instance-name>.
# In the same dir, we also save a copy of each Perforce config file that lives outside the moved volumes to the
# perforce dir, and a description of the Perforce server (including the mode and owner of each saved file, and of each
# Perforce dir that lives outside the moved volumes) to perforce.json.
#
# Like run_server_default_pre_update.py, you can run this script as many times as you want before an update
# (each run deletes and replaces the saved files), and you need to run it again before each update.
#
# Requires the system ssh client and the p4 client (see --p4-bin). See run_server_default_pre_update.py for how
# AWS credentials are read. If P4PASSWD is set, we use it as the password for --p4-admin-user. Otherwise, we prompt for
# it. We log in as --p4-admin-user, and check the Perforce server from this machine (see
# spear.server.check_local_perforce_connection(...)).
#
# Example:
#
#     python run_server_perforce_pre_update.py \
#         --aws-ami-id ami-00123456789abcdef \
#         --aws-instance-name my-aws-instance \
#         --aws-region us-west-1 \
#         --ssh-key ~/.ssh/aws/my-aws-key-pair.pem \
#         --p4-bin /path/to/p4
#

import argparse
import os
import posixpath
import shlex
import spear
import subprocess


parser = argparse.ArgumentParser()
parser.add_argument("--aws-ami-id", required=True) # AMI for the new instance
parser.add_argument("--aws-instance-name", required=True) # value of the instance's Name tag
parser.add_argument("--aws-region", required=True)
parser.add_argument("--ssh-key", required=True)
parser.add_argument("--aws-profile")
parser.add_argument("--p4-port")
parser.add_argument("--local-output-dir", default=spear.path.realpath(os.path.dirname(__file__), "tmp", "run_server"))
parser.add_argument("--p4-admin-user", default="super") # Perforce user with super access
parser.add_argument("--p4-bin", default="p4")
parser.add_argument("--ssh-port", type=int, default=22)
parser.add_argument("--ssh-user", default="ubuntu")
args = parser.parse_args()

server_type = "perforce"

p4dctl_conf_file = "/etc/perforce/p4dctl.conf"

perforce_backup_files = [
    p4dctl_conf_file,
    "/etc/logrotate.d/perforce",
    "/etc/cron.d/p4-server",
    "/opt/perforce/sbin/p4d-maintenance.sh",
    "/etc/apt/sources.list.d/perforce.list"]


def check_remote_perforce_server(p4d_server):
    spear.log(f"Checking remote Perforce server '{p4d_server['name']}'...")

    db_user_file = posixpath.join(p4d_server["root"], "db.user")
    maintenance_log_file = posixpath.join(posixpath.dirname(p4d_server["root"]), "journals", "maintenance.log")

    assert spear.server.is_remote_perforce_server_running(args=args, p4d_server=p4d_server)

    p4d_version = spear.server.run_remote_cmd(args=args, remote_cmd="p4d -V", stdout=subprocess.PIPE, text=True).stdout
    rev_lines = [ line for line in p4d_version.splitlines() if line.startswith("Rev. ") ]
    assert len(rev_lines) == 1
    spear.log("p4d version: ", rev_lines[0])

    # We read each file's mode and owner too, so we can restore them on the new instance.
    backup_files = {}
    for path in perforce_backup_files:
        spear.log("Reading file to back up: ", path)
        path_stat = spear.server.get_remote_stat(args=args, path=path)
        assert path_stat["type"] == "regular file"
        contents = spear.server.run_remote_cmd(args=args, remote_cmd=f"sudo -n cat {shlex.quote(path)}", stdout=subprocess.PIPE).stdout
        backup_files[path] = {"mode": path_stat["mode"], "owner": path_stat["owner"], "group": path_stat["group"], "size": len(contents), "contents": contents}
    spear.server.log_table(rows=[ {"Path": path, "Mode": f["mode"], "Owner": f["owner"], "Group": f["group"], "Size": f["size"]} for path, f in backup_files.items() ])

    # The perforce user's UID and GID must match the owner of the database files, because we will need to
    # recreate the perforce user with the same UID and GID on the new instance.
    user_uid = spear.server.run_remote_cmd(args=args, remote_cmd="id -u perforce", stdout=subprocess.PIPE, text=True).stdout.strip()
    user_gid = spear.server.run_remote_cmd(args=args, remote_cmd="id -g perforce", stdout=subprocess.PIPE, text=True).stdout.strip()
    file_uid_gid = spear.server.run_remote_cmd(args=args, remote_cmd=f"sudo -n stat -c '%u %g' {shlex.quote(db_user_file)}", stdout=subprocess.PIPE, text=True).stdout.split()
    spear.log(f"perforce user UID/GID: {user_uid}/{user_gid}")
    spear.log(f"{db_user_file} UID/GID: {file_uid_gid[0]}/{file_uid_gid[1]}")
    assert user_uid != ""
    assert user_gid != ""
    assert file_uid_gid == [user_uid, user_gid]

    p4dctl_conf = backup_files[p4dctl_conf_file]["contents"].decode()
    maintenance_lines = [ line.strip() for line in p4dctl_conf.splitlines() if "MAINTENANCE" in line ]
    spear.log(f"MAINTENANCE lines in {p4dctl_conf_file}: ", maintenance_lines)
    assert len(maintenance_lines) == 1
    assert "".join(maintenance_lines[0].split()) == "MAINTENANCE=true"

    spear.server.run_remote_cmd(args=args, remote_cmd=f"sudo -n tail -n 5 {shlex.quote(maintenance_log_file)}")

    spear.log(f"Finished checking remote Perforce server '{p4d_server['name']}'.")

    return {"p4d_version": rev_lines[0], "perforce_uid": int(user_uid), "perforce_gid": int(user_gid), "backup_files": backup_files}


if __name__ == "__main__":

    # local
    p4_bin = spear.server.check_local_p4(args=args)
    p4_password = spear.server.get_local_p4_password(args=args)
    p4_env = spear.server.get_local_p4_env()

    # aws
    aws_session = spear.server.create_aws_session(aws_region=args.aws_region, aws_profile=args.aws_profile)
    aws_instance_desc = spear.server.check_aws_instance(args=args, aws_session=aws_session, server_type=server_type)
    aws_instance = aws_instance_desc["aws_instance"]

    # remote
    p4d_server = spear.server.get_remote_p4d_server(args=args)
    perforce_remote = check_remote_perforce_server(p4d_server=p4d_server)
    perforce_dirs = spear.server.check_remote_perforce_dirs(args=args, p4d_server=p4d_server, data_mount_points=aws_instance_desc["remote_volumes"]["data_mount_points"])

    # local
    p4_port = spear.server.get_local_p4_port(args=args, p4d_server=p4d_server, public_ip_address=aws_instance["PublicIpAddress"])
    spear.server.check_local_perforce_connection(args=args, p4_bin=p4_bin, p4_env=p4_env, p4_port=p4_port, p4_password=p4_password)
    spear.server.write_local_output_files(args=args, aws_instance_desc=aws_instance_desc, server_type=server_type)
    spear.server.write_local_perforce_output_files(args=args, p4d_server=p4d_server, perforce_remote=perforce_remote, perforce_dirs=perforce_dirs, p4_port=p4_port)

    spear.log(
        f"The instance {aws_instance['InstanceId']} named '{args.aws_instance_name}' passed all checks, ",
        f"and the files for this update were saved to {spear.server.get_local_output_dir(args=args)}. Nothing has been changed yet. ",
        "To perform the update, run run_server_perforce_update.py with the same --aws-instance-name and --local-output-dir.")

    spear.log("Done.")
